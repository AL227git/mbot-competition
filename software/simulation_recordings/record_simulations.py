#!/usr/bin/env python3
"""Offline MuJoCo recording harness using the supplied physics, arena and route.

This uses ground-truth feedback and known-map planning (not ROS, SLAM, or
the original competition mission node). No physical robot connects.
"""
import argparse, csv, heapq, json, math, os, subprocess, sys, tempfile
from pathlib import Path
os.environ.setdefault('MUJOCO_GL','egl')
import mujoco
import numpy as np
from scipy.ndimage import distance_transform_edt
from PIL import Image, ImageDraw, ImageFont
import yaml
HERE=Path(__file__).resolve().parent
LABS=HERE.parent/'mbot_ros_labs'
sys.path.insert(0,str(LABS/'sim'))
from fake_mbot_core import DiffDrive, World, wrap
from fake_camera import load_boxes, camera_pose, visible_tags
import warehouse
from physics_core_offline import PhysicsRobot, CRATE_H
OUT=HERE.parents[1]/'results'/'simulations'
DT=.04
FONT='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
def font(n,b=False):
    try:return ImageFont.truetype(BOLD if b else FONT,n)
    except OSError:return ImageFont.load_default(size=n)
def pos(r):return np.array([r.x,r.y])
def angle(a,b):return math.atan2(b[1]-a[1],b[0]-a[0])
def distance(a,b):return float(np.linalg.norm(np.asarray(a)-np.asarray(b)))
def point(b,a,d):return (b.x+d*math.cos(a),b.y+d*math.sin(a))

class Planner:
    """Known-map clearance A*, with unobstructed segment pruning."""
    def __init__(self,w,boxes=(),clear=.13,avoid=(),hold=None):
        self.w=w
        grid=w.blocked.copy()
        for i,b in enumerate(boxes):
            if i==hold or i in avoid:continue
            gx,gy=w.to_cell(b.x,b.y)
            rad=int(math.ceil(.075/w.res))
            grid[max(0,gy-rad):min(w.h,gy+rad+1),max(0,gx-rad):min(w.w,gx+rad+1)]=True
        self.safe=distance_transform_edt(~grid)*w.res>=clear
    def xy(self,c):
        return np.array([self.w.ox+(c[0]+.5)*self.w.res,self.w.oy+(c[1]+.5)*self.w.res])
    def cell(self,xy):
        gx,gy=self.w.to_cell(*xy);return int(gx),int(gy)
    def valid(self,c):
        x,y=c;return 0<=x<self.w.w and 0<=y<self.w.h and self.safe[y,x]
    def line(self,a,b):
        n=max(2,int(distance(a,b)/(.5*self.w.res))+1)
        xx,yy=self.w.to_cell(np.linspace(a[0],b[0],n),np.linspace(a[1],b[1],n))
        if np.any(xx<0) or np.any(yy<0) or np.any(xx>=self.w.w) or np.any(yy>=self.w.h):return False
        return bool(np.all(self.safe[yy,xx]))
    def nearest(self,c):
        if self.valid(c):return c
        x,y=c;choices=[(a,b) for a in range(x-8,x+9) for b in range(y-8,y+9) if self.valid((a,b))]
        if not choices:raise RuntimeError('no nearby clear cell')
        return min(choices,key=lambda v:distance(v,c))
    def path(self,start,goal):
        start=np.array(start);goal=np.array(goal)
        if self.line(start,goal):return [goal]
        s,g=self.nearest(self.cell(start)),self.cell(goal)
        if not self.valid(g):raise RuntimeError('goal not clear')
        q=[(distance(s,g),0.,s)];cost={s:0};prev={}; offsets=[(a,b) for a in (-1,0,1) for b in (-1,0,1) if (a,b)!=(0,0)]
        while q:
            _,c,u=heapq.heappop(q)
            if c>cost[u]+1e-8:continue
            if u==g:break
            for dx,dy in offsets:
                v=u[0]+dx,u[1]+dy
                if not self.valid(v) or (dx and dy and not(self.valid((u[0]+dx,u[1])) and self.valid((u[0],u[1]+dy)))):continue
                nc=c+math.hypot(dx,dy)
                if nc<cost.get(v,float('inf')):
                    cost[v]=nc;prev[v]=u;heapq.heappush(q,(nc+distance(v,g),nc,v))
        if g not in cost:raise RuntimeError('no path')
        cells=[g]
        while cells[-1]!=s:cells.append(prev[cells[-1]])
        pts=[start]+[self.xy(c) for c in reversed(cells)]+[goal]
        out=[];i=0
        while i<len(pts)-1:
            j=len(pts)-1
            while j>i+1 and not self.line(pts[i],pts[j]):j-=1
            out.append(pts[j]);i=j
        return out

class Session:
    def __init__(self,name,w,start,boxes=(),fork=False,record=True,plan_world=None):
        self.name=name;self.world=w;self.plan_world=plan_world or w;self.boxes=list(boxes)
        old=DiffDrive(*start,.38,1.6,.6,4.,0.,0.,np.random.default_rng(12))
        self.r=PhysicsRobot(old,w,self.boxes,.028)
        # Render-only palette; collision geometry is unchanged.
        for i,n in enumerate(self.r.names):
            if n.startswith('wall'):
                size=self.r.m.geom_size[i]
                self.r.m.geom_rgba[i]=(.45,.59,.64,1) if max(size[:2])>.85 and min(size[:2])>.35 else (.09,.17,.23,1)
            if n=='floor':self.r.m.geom_rgba[i]=(.87,.86,.75,1)
        if not fork:
            for i,n in enumerate(self.r.names):
                if n.startswith('fork'):
                    self.r.m.geom_contype[i]=0;self.r.m.geom_conaffinity[i]=0;self.r.m.geom_rgba[i,3]=0
        self.start=np.array(start);self.phase='Initialize';self.t=0.;self.snap=[];self.rows=[];self.events=[];self.bumps=0;self.next_record=0.;self.record=record
        self.interval=.10 if name.startswith('event1') else .45 if name.startswith('event2') else .60
        self.feedback=None;self.planning_boxes=self.boxes;self.mapper=None;self.next_scan=0.;self.map_frames=[];self.tags=set();self.lift_peak=0;self.peak_z=[0.]*len(boxes);self.tags_order=[];self.path=[]
        self.step(0,0,0.6)
    def log(self,label):
        self.phase=label;self.events.append({'sim_s':round(self.t,2),'status':label});print(self.name,round(self.t,1),label,flush=True)
    def step(self,v,w,secs=DT):
        for _ in range(max(1,round(secs/DT))):
            self.r.set_cmd(v,w);self.r.step(DT);self.t+=DT
            if self.mapper is not None and self.t+1e-8>=self.next_scan:
                self.mapper.observe(self.r.x,self.r.y,self.r.theta)
                self.next_scan=self.t+.18
            self.bumps+=int(self.r.bumped);self.lift_peak=max(self.lift_peak,self.r.lift)
            for i,b in enumerate(self.boxes):self.peak_z[i]=max(self.peak_z[i],b.z)
            if self.t+1e-8>=self.next_record:
                self.next_record+=self.interval
                if self.record:
                    self.snap.append((self.r.d.qpos.copy(),self.phase,self.t,tuple(self.tags_order),tuple(self.r.held())))
                    self.map_frames.append(self.mapper.preview() if self.mapper is not None else None)
                self.rows.append([round(self.t,3),self.r.x,self.r.y,self.r.theta,self.r.lift,self.phase,int(self.r.bumped),*([b.z for b in self.boxes])])
    def settle(self,s=.35):self.step(0,0,s)
    def feedback_pose(self):
        return self.feedback() if self.feedback is not None else (self.r.x,self.r.y,self.r.theta)
    def xy(self):return np.array(self.feedback_pose()[:2])
    def heading(self):return self.feedback_pose()[2]
    def rotate(self,theta,tol=.018):
        start=self.t
        while self.t-start<15:
            e=wrap(theta-self.heading())
            if abs(e)<tol and abs(self.r.w)<.10:self.settle(.16);return True
            self.step(0,float(np.clip(3*e,-1.25,1.25)))
        self.settle();return False
    def drive(self,goal,v=.25,tol=.014,reverse=False,timeout=30):
        goal=np.asarray(goal);start=self.t
        while self.t-start<timeout:
            dx=goal-self.xy();d=float(np.linalg.norm(dx))
            if d<tol:self.settle(.20);return True
            yaw=math.atan2(dx[1],dx[0]); yaw=wrap(yaw+math.pi) if reverse else yaw
            err=wrap(yaw-self.heading())
            cmd=min(v,1.6*d)*max(0.,math.cos(err)) if abs(err)<.60 else 0.
            self.step(-cmd if reverse else cmd,float(np.clip(3*err,-1.2,1.2)))
        self.settle();print('drive timeout',goal,pos(self.r),flush=True);return False
    def nav(self,goal,clear=.13,hold=None,ignore=(),v=.22):
        try:path=Planner(self.plan_world,self.planning_boxes,clear,ignore,hold).path(self.xy(),goal)
        except RuntimeError as e:print('planner failed',goal,e,flush=True);return False
        for p in path:
            if not self.rotate(angle(self.xy(),p)):return False
            if not self.drive(p,v,tol=.018):return False
        return True
    def lift(self,h):
        self.r.lift_goal=h
        st=self.t
        while self.t-st<8 and abs(self.r.lift-h)>.0025:self.step(0,0)
        self.settle(.5)
    def finish(self,status,extra):
        self.log(status);self.settle(1.2)
        out=OUT/self.name;out.mkdir(parents=True,exist_ok=True)
        header=['sim_s','x_m','y_m','yaw_rad','lift_m','phase','wall_contact_step']+[f'crate{i}_bottom_m' for i in range(len(self.boxes))]
        with (out/'trajectory.csv').open('w',newline='') as f:
            wr=csv.writer(f);wr.writerow(header);wr.writerows(self.rows)
        summary={'event':self.name,'engine':f'MuJoCo {mujoco.__version__}','controller':'offline ground-truth pose feedback and high-level known-map planning; no ROS or SLAM','duration_sim_s':round(self.t,3),'start_pose':self.start.tolist(),'end_pose':[self.r.x,self.r.y,self.r.theta],'return_position_error_cm':round(distance(pos(self.r),self.start[:2])*100,2),'return_heading_error_deg':round(abs(math.degrees(wrap(self.r.theta-self.start[2]))),2),'wall_contact_control_steps':self.bumps,'phase_log':self.events,**extra}
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary,indent=1),flush=True)
        if self.record:self.render(out)
        return summary
    def render(self,out):
        r=self.r;w=self.world
        print('Rendering',self.name,len(self.snap),'frames',flush=True)
        # Bound the view by actual visited poses plus map extent for the world.
        q=np.array([s[0][r.adr] for s in self.snap])
        if self.name.startswith('event3'):
            xlim=(-.42,2.1);ylim=(-.3,2.3)
        elif self.name.startswith('event1'): xlim=(-.40,2.15);ylim=(-.40,1.50)
        else: xlim=(-.30,3.55);ylim=(-.95,1.10)
        mx,my=(sum(xlim)/2,sum(ylim)/2)
        cam=mujoco.MjvCamera();cam.lookat[:]=[mx,my,0];cam.distance=max(xlim[1]-xlim[0],ylim[1]-ylim[0])*1.65;cam.azimuth=90;cam.elevation=-60
        renderer=mujoco.Renderer(r.m,height=540,width=900)
        # Encode directly from actual render frames; trajectory is a separate measured-state view.
        path=out/f'{self.name}-mujoco.mp4'
        proc=subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','12','-i','-','-c:v','libx264','-preset','veryfast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
        # Convert provided occupancy map into inset with a fixed world frame.
        bx,by,bw,bh=922,383,330,268
        def project(x,y):
            s=min((bw-16)/(xlim[1]-xlim[0]),(bh-16)/(ylim[1]-ylim[0]))
            return (bx+bw/2+(x-mx)*s,by+bh/2-(y-my)*s)
        xx0,yy1=project(xlim[0],ylim[0]);xx1,yy0=project(xlim[1],ylim[1])
        mapimg=Image.new("RGB",(w.w,w.h),(88,112,124)) if self.mapper is not None else Image.fromarray(np.where(np.flipud(w.blocked),66,230).astype("uint8"),"L").convert("RGB")
        gx0,gy0=w.to_cell(*[xlim[0],ylim[0]]);gx1,gy1=w.to_cell(xlim[1],ylim[1])
        # Clamp bounds, account for map vertical flip.
        gx0=max(0,int(gx0));gy0=max(0,int(gy0));gx1=min(w.w,int(gx1));gy1=min(w.h,int(gy1))
        crop=mapimg.crop((gx0,w.h-gy1,gx1,w.h-gy0))
        p0,p1=project(w.ox+gx0*w.res,w.oy+gy1*w.res),project(w.ox+gx1*w.res,w.oy+gy0*w.res)
        sz=(max(1,int(p1[0]-p0[0])),max(1,int(p1[1]-p0[1])));crop=crop.resize(sz,Image.Resampling.NEAREST)
        base=Image.new('RGB',(1280,720),'#152b3b');base.paste(crop,(int(p0[0]),int(p0[1])))
        track=[]
        try:
            for i,(state,phase,t,tagorder,held) in enumerate(self.snap):
                r.d.qpos[:]=state;r.d.qvel[:]=0;mujoco.mj_forward(r.m,r.d)
                p=state[r.adr]
                if self.name.startswith('event3'):
                    close=any(k in phase.lower() for k in ('insert','raise','lifted','approach stack','lower','withdraw','stack achieved'))
                    if close:
                        cam.lookat[:]=[p[0]+.13*math.cos(p[2]),p[1]+.13*math.sin(p[2]),.09]
                        cam.distance=.85;cam.azimuth=math.degrees(p[2])+65;cam.elevation=-50
                    else:
                        cam.lookat[:]=[mx,my,0];cam.distance=max(xlim[1]-xlim[0],ylim[1]-ylim[0])*1.65
                        cam.azimuth=90;cam.elevation=-60
                renderer.update_scene(r.d,camera=cam)
                raw=renderer.render()
                im=base.copy();im.paste(Image.fromarray(raw),(10,100))
                if self.mapper is not None and self.map_frames[i] is not None:
                    mm=Image.fromarray(self.map_frames[i]).convert('RGB').crop((gx0,w.h-gy1,gx1,w.h-gy0)).resize(sz,Image.Resampling.NEAREST)
                    im.paste(mm,(int(p0[0]),int(p0[1])))
                d=ImageDraw.Draw(im)
                d.text((22,18),self.name.upper()+'  |  MBOT MuJoCo physics',font=font(32,True),fill='white')
                d.text((23,61),'Offline physics test • simulated sensors / controller • not a ROS competition run',font=font(19),fill='#a4e4e0')
                p=state[r.adr]
                if track and distance(track[-1],project(*p[:2]))>52:track=[]
                track.append(project(*p[:2]))
                if len(track)>1:d.line(track,fill='#36bbbd',width=3)
                tx,ty=track[-1];d.ellipse((tx-5,ty-5,tx+5,ty+5),fill='#ffbe4d');d.line((tx,ty,tx+12*math.cos(p[2]),ty-12*math.sin(p[2])),fill='#fff7d1',width=3)
                d.text((927,103),f'{t:6.1f} s',font=font(42,True),fill='white');d.text((931,157),'SIMULATED TIME',font=font(15),fill='#82d5d6')
                d.text((927,190),f'X  {p[0]:+.2f} m\nY  {p[1]:+.2f} m\nYaw  {math.degrees(wrap(p[2])):+.0f}°',font=font(23),fill='white',spacing=9)
                if self.name.startswith('event2'):d.text((927,304),f'Visit order: {", ".join(map(str,tagorder)) or "—"}',font=font(19),fill='#ffcf73')
                if self.name.startswith('event3'):
                    d.text((927,285),f'Fork: {state[r.lift_adr]*1000:.0f} mm\nHeld pair: {", ".join(self.boxes[k].name for k in held) or "none"}',font=font(19),fill='#ffcf73',spacing=4)
                    d.text((927,337),'Custom48h12 • IDs 1–8',font=font(16,True),fill='#82d5d6')
                d.text((927,360),('Observed lidar map / path' if self.mapper is not None else 'Measured trajectory'),font=font(18,True),fill='white')
                d.text((22,660),phase,font=font(22 if len(phase)>65 else 25,True),fill='#ffffff');d.text((927,660),f'{12*self.interval:.2f}× time playback',font=font(16),fill='#b7e4e4')
                proc.stdin.write(np.asarray(im,dtype=np.uint8).tobytes())
                if i==len(self.snap)-1:im.save(out/'thumbnail.png')
                if i%200==0:print('render',self.name,i,'/',len(self.snap),flush=True)
        finally:
            proc.stdin.close();rc=proc.wait();renderer.close()
        if rc:raise RuntimeError('ffmpeg failed')
        print('Saved',path,flush=True)

if __name__=='__main__':
    from advanced_runs import main
    main()
