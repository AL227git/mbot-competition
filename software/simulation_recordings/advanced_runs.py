"""Expanded offline physics missions. Real MuJoCo contacts and sensor-derived map.
The controller remains independent of the original ROS2 competition stack.
"""
from __future__ import annotations
import record_simulations as base
from record_simulations import *
import physics_core_offline as pc

def plan_cost(pl,start,goal):
    p=pl.path(start,goal)
    return sum(distance(a,b) for a,b in zip([np.asarray(start)]+p,p))

def clear_line(w,a,b,radius):
    for t in np.linspace(0,1,max(3,int(distance(a,b)/.015)+1)):
        q=np.array(a)*(1-t)+np.array(b)*t
        if w.collides(*q,radius):return False
    return True

def check_stack(g,d):
    return bool(g.upright and d.upright and abs(g.z-d.z-CRATE_H)<.012 and distance((g.x,g.y),(d.x,d.y))<.035)

def warehouse_all(record=True):
    with tempfile.TemporaryDirectory() as tmp:
        warehouse.write(tmp)
        w=World(str(Path(tmp)/'world.yaml'));p=World(str(Path(tmp)/'map.yaml'))
        boxes=load_boxes(str(Path(tmp)/'boxes.yaml'))
        start=warehouse.red_start(12)
        s=Session('event3',w,start,boxes,True,record,p)
        outcomes=[]
        # The original arena specifically notes green crate 1 obstructs crate 0.
        for i in [1,0,2,3]:
            b=boxes[i];j=next(k for k in range(4,8) if boxes[k].name==b.name);d=boxes[j]
            s.log(f'Find green {b.name}; match red {d.name}')
            candidates=[]
            for face in [b.yaw,wrap(b.yaw+math.pi)]:
                for dist in [.36,.30,.27,.40,.33]:
                    q=point(b,face,dist)
                    for clear in [.17,.145,.13]:
                        try:
                            cost=plan_cost(Planner(p,boxes,clear),pos(s.r),q)
                            # Approach corridor must not touch another crate or wall as we enter.
                            end=point(b,face,.137)
                            if not clear_line(w,q,end,.095):continue
                            if any(k!=i and k!=j and distance(end,(ob.x,ob.y))<.18 for k,ob in enumerate(boxes)):continue
                            candidates.append((cost+(.17-clear)*5,q,face,clear))
                            break
                        except RuntimeError:continue
            if not candidates:
                s.log(f'No approach path to {b.name}');outcomes.append({'pair':b.name,'stacked':False,'reason':'no approach'});continue
            picked=False;stacked=False
            for _,q,face,cl in sorted(candidates,key=lambda x:x[0])[:5]:
                if s.t>570:break
                s.log(f'Navigate to green {b.name} pickup side')
                if not s.nav(q,cl,v=.22):continue
                yaw=wrap(face+math.pi)
                if not s.rotate(yaw,.010):continue
                # Precise, feedback-based docking using observed crate center and slot orientation.
                face=b.yaw if abs(wrap(face-b.yaw))<math.pi/2 else wrap(b.yaw+math.pi)
                yaw=wrap(face+math.pi)
                q2=point(b,face,.245)
                s.drive(q2,.075,.004,timeout=10);s.rotate(yaw,.010)
                s.log(f'Insert fork into pallet {b.name}')
                entry=point(b,face,.137)
                s.drive(entry,.040,.0028,timeout=10);s.rotate(yaw,.010)
                s.log(f'Raise fork with crate {b.name}');s.lift(.139)
                if b.z>.09:
                    picked=True;break
                s.log(f'Pickup missed; lower fork and retry {b.name}');s.lift(0)
                s.drive(point(b,face,.31),.065,.011,True,timeout=12)
            if not picked:
                outcomes.append({'pair':b.name,'stacked':False,'reason':'pickup miss'});continue
            s.log(f'Lifted {b.name}; reverse from bay')
            retreat=point(b,face,.36)
            if not s.drive(retreat,.085,.013,True,timeout=16):
                s.log('Retreat limited; attempt planned transport from actual pose')
            opts=[]
            # Red-side approach can be any clear direction, since crate is stacked from above.
            for a in [d.yaw,wrap(d.yaw+math.pi),wrap(d.yaw+math.pi/2),wrap(d.yaw-math.pi/2)]:
                for rr in [.38,.34,.30,.42]:
                    xy=point(d,a,rr)
                    if not clear_line(w,xy,point(d,a,.135),.105):continue
                    for cl in [.19,.175,.16]:
                        try:
                            cost=plan_cost(Planner(p,boxes,cl,hold=i),pos(s.r),xy)
                            opts.append((cost+(.19-cl)*8,xy,a,cl));break
                        except RuntimeError:continue
            for _,q,a,cl in sorted(opts,key=lambda x:x[0])[:5]:
                if b.z<.08 or s.t>570:break
                s.log(f'Transport {b.name} toward matching red crate')
                if not s.nav(q,cl,i,v=.15):continue
                yaw=wrap(a+math.pi)
                if not s.rotate(yaw,.010):continue
                if b.z<.08:break
                # Measure actual carried position including lateral deviation.
                u=np.array([math.cos(yaw),math.sin(yaw)])
                delta=np.array([b.x,b.y])-pos(s.r)
                ahead=float(delta@u)
                if not .085<ahead<.23:continue
                goal=np.array([d.x,d.y])-delta
                s.log(f'Approach stack alignment {b.name}')
                if not clear_line(w,pos(s.r),goal,.100):
                    print('unsafe final approach',b.name,goal,flush=True);continue
                if not s.drive(goal,.038,.003,timeout=15):
                    print('stack approach blocked',b.name,flush=True);continue
                s.rotate(yaw,.010)
                print('before lower',b.name,'green',b.x,b.y,b.z,'red',d.x,d.y,d.z,flush=True)
                s.log(f'Lower onto matching red crate {b.name}')
                s.lift(.1245)
                s.log(f'Withdraw fork from stack {b.name}')
                s.drive(point(d,a,.36),.06,.013,True,timeout=18)
                s.lift(0.0);s.settle(.8)
                stacked=check_stack(b,d)
                if stacked:
                    s.log(f'Stack {b.name} achieved');break
                # Lifting again would require a new pick, don't fabricate success.
                break
            outcomes.append({'pair':b.name,'pickup':picked,'stacked':stacked,'height_difference_m':round(b.z-d.z,4),'xy_error_cm':round(distance((b.x,b.y),(d.x,d.y))*100,2)})
            if not stacked:
                s.log(f'Stack failed for {b.name}; stop if load remains')
                if s.r.held():break
        s.settle(2.0)
        final=[]
        for i,b in enumerate(boxes[:4]):
            d=next(q for q in boxes[4:] if q.name==b.name)
            final.append({'pair':b.name,'stacked':check_stack(b,d),'height_difference_m':round(b.z-d.z,4),'xy_error_cm':round(distance((b.x,b.y),(d.x,d.y))*100,2)})
        count=sum(x['stacked'] for x in final)
        s.finish(f'{count}/4 matching stacks verified at final state',{'initial_placement_seed':12,'stack_attempts':outcomes,'final_stacks':final,'stacked_pair_count':count,'full_four_pair_mission_tested':True,'all_four_stacked':count==4,'rendered_marker_family':'tagCustom48h12','rendered_marker_ids':list(range(1,9)),'marker_source_decode_verified':True,'mission_perception':'ideal robot and crate poses; no camera-decoded control'})


class Mapper:
    """Integrates wall ray endpoints and free-space evidence in an initially blank grid."""
    def __init__(self,world):
        self.world=world;self.free=np.zeros((world.h,world.w),bool);self.hit=self.free.copy()
        self.angles=np.arange(180)*2*math.pi/180
        self.active=True;self.scans=0
    def observe(self,x,y,theta):
        if not self.active:return
        w=self.world;a=self.angles+theta
        ranges=w.cast(x,y,a,.04,4.0)
        d=np.arange(.015,4.01,w.res*.40)
        rg=np.where(np.isfinite(ranges),ranges,4.)
        xx,yy=w.to_cell(x+np.cos(a)[:,None]*d,y+np.sin(a)[:,None]*d)
        valid=(d<rg[:,None]-.012)&(xx>=0)&(xx<w.w)&(yy>=0)&(yy<w.h)
        self.free[yy[valid],xx[valid]]=True
        h=np.isfinite(ranges)
        xx,yy=w.to_cell(x+np.cos(a[h])*ranges[h],y+np.sin(a[h])*ranges[h])
        valid=(xx>=0)&(xx<w.w)&(yy>=0)&(yy<w.h)
        self.hit[yy[valid],xx[valid]]=True;self.scans+=1
    def preview(self):
        a=np.full((*self.free.shape,3),[88,112,124],np.uint8)
        a[self.free]=[241,235,211];a[self.hit]=[16,42,58]
        return np.flipud(a)
    def save(self,out):
        out.mkdir(parents=True,exist_ok=True)
        a=np.full(self.free.shape,205,np.uint8);a[self.free]=254;a[self.hit]=0
        Image.fromarray(np.flipud(a)).save(out/'observed_map.pgm')
        Image.fromarray(self.preview()).save(out/'observed_map.png')
        meta={'image':'observed_map.pgm','resolution':self.world.res,'origin':[self.world.ox,self.world.oy,0.0],'negate':0,'occupied_thresh':.65,'free_thresh':.196}
        (out/'observed_map.yaml').write_text(yaml.safe_dump(meta))
        return {'scan_count':self.scans,'observed_free_cells':int((self.free&~self.hit).sum()),'observed_occupied_cells':int(self.hit.sum())}

def event1_run(mapping,record=True):
    base.DT=.02
    name='event1-mapping' if mapping else 'event1-speed'
    w=World(str(LABS/'sim/worlds/event1.yaml'));s=Session(name,w,(0.,0.,0.),record=record)
    if mapping:s.mapper=Mapper(w);s.log('Start lidar mapping run')
    else:s.log('Start high-performance simulated speed run')
    # High-performance profile is deliberately distinct from the measured hardware limits.
    if mapping: vmax,a,wmax,alpha,kp,kw,force,torque=.34,3.,2.2,20.,9.,10.,12.,1.8
    else:vmax,a,wmax,alpha,kp,kw,force,torque=3.0,32.,16.,200.,24.,32.,85.,10.
    r=s.r;r.max_v=vmax;r.max_accel=a;r.max_w=wmax;r.max_alpha=alpha;r.push_force=force;r.side_force=force*1.8;r.turn_torque=torque
    r.d.qvel[:]=0
    cfg=yaml.safe_load((LABS/'mbot_competition/config/competition.yaml').read_text())
    target=np.zeros(2);yaw=0.;done=turns=0;start=s.t;ok=True
    for m in cfg['event1']['route']['movements']:
        st=s.t
        if m['type']=='turn':
            yaw=wrap(yaw+math.radians(m['angle'])*(1 if m['direction']=='left' else -1))
            s.log(f'Turn {m["direction"]} {m["angle"]}°')
            while s.t-st<5:
                e=wrap(yaw-r.theta)
                if abs(e)<.013 and abs(r.d.qvel[r.dof[2]])<.16:break
                wcmd=math.copysign(min(wmax,kw*abs(e),math.sqrt(2*alpha*abs(e))),e)
                s.step(0,wcmd,.02)
            else:ok=False;break
            turns+=1
        else:
            u=np.array([math.cos(yaw),math.sin(yaw)]);l=np.array([-u[1],u[0]])
            target+=float(m['distance'])*u
            s.log(f'Route segment {done+1}: {m["distance"]:.4f} m')
            while s.t-st<10:
                err=target-pos(r);ahead=float(err@u);lat=float(err@l)
                if abs(ahead)<.012 and abs(lat)<.025 and np.linalg.norm(r.d.qvel[r.dof[:2]])<.10:break
                vcmd=math.copysign(min(vmax,kp*abs(ahead),math.sqrt(2*a*abs(ahead))),ahead)
                th=yaw+math.atan2(lat,max(.18,abs(ahead)))*(1 if ahead>=0 else -1)
                s.step(vcmd,float(np.clip(kw*wrap(th-r.theta),-wmax,wmax)),.02)
            else:ok=False;break
            done+=1
        print('segment seconds',round(s.t-st,2),'pose',r.x,r.y,r.theta,flush=True)
    duration=round(s.t-start,3)
    extra={'completed_forward_segments':done,'completed_turns':turns,'total_forward_segments':8,'route_completed':ok,'route_time_s':duration,
        'target_route':'supplied competition.yaml relative route','target_seconds':30 if mapping else 10,'target_met':ok and (27<=duration<=33 if mapping else duration<10),
        'drive_profile':{'max_linear_m_s':vmax,'max_angular_rad_s':wmax,'max_linear_accel_m_s2':a,'max_angular_accel_rad_s2':alpha,'max_push_N':force,'max_turn_Nm':torque},
        'controller':'offline MuJoCo dynamics; ideal pose feedback; modified drive envelope (not physical hardware rating)' }
    if mapping:extra.update(s.mapper.save(OUT/name));extra['controller']+='; simulated lidar ray integration'
    s.finish('Route completed' if ok else 'Route test stopped',extra)
    base.DT=.04

def approach(s,boxes,plan,tag,scouting=False):
    """Choose a pose facing the requested odd-ID tag from mapped geometry."""
    b=next(b for b in boxes if any(k==tag for k,_ in b.tags));opts=[]
    pl=Planner(plan,boxes,.125)
    for face_id,face in b.tags:
        if face_id!=tag:continue
        a=b.yaw+face
        for rad in (.35,.30,.40,.25,.45):
            xy=point(b,a,rad);yaw=wrap(a+math.pi)
            if not pl.valid(pl.cell(xy)):continue
            try:cost=plan_cost(pl,s.xy(),xy)
            except RuntimeError:continue
            cx,cy,th=camera_pose(*xy,yaw)
            if tag in [t[0] for t in visible_tags(boxes,plan,cx,cy,th)]:
                opts.append((cost,xy,yaw))
    if not opts:return None
    for _,xy,yaw in sorted(opts,key=lambda x:x[0])[:4]:
        if s.nav(xy,.125) and s.rotate(yaw):
            cx,cy,th=camera_pose(s.r.x,s.r.y,s.r.theta)
            detections=visible_tags(s.boxes,s.world,cx,cy,th)
            found=next((d for d in detections if d[0]==tag),None)
            if found is not None:return found
            # Reorientation searches the neighbouring camera field of view.
            for offset in [-.15,.15,-.30,.30]:
                s.rotate(wrap(yaw+offset))
                det=visible_tags(s.boxes,s.world,*camera_pose(s.r.x,s.r.y,s.r.theta))
                found=next((d for d in det if d[0]==tag),None)
                if found is not None:return found
    return None

def tag_box(detection,pose):
    from scipy.spatial.transform import Rotation
    from fake_camera import Box
    tag,t,q,_=detection
    cx,cy,th=camera_pose(*pose);f=np.array([math.cos(th),math.sin(th)]);r=np.array([math.sin(th),-math.cos(th)])
    center=np.array([cx,cy])+r*t[0]+f*t[2]
    n=Rotation.from_quat(q).as_matrix()[:,2]
    normal=r*n[0]+f*n[2];center-=.05*normal
    return Box(*center,math.degrees(math.atan2(normal[1],normal[0])),[tag,tag+1,tag,tag+1])

def register_scan(mapper,ranges):
    """Global coarse-to-fine likelihood field matching. No hidden pose input."""
    from scipy.ndimage import map_coordinates
    w=mapper.world
    edt=distance_transform_edt(~mapper.hit)*w.res
    valid=np.isfinite(ranges);angles=mapper.angles[valid][::2];rr=ranges[valid][::2]
    free=mapper.free&~mapper.hit
    clear=distance_transform_edt(free)*w.res>.105
    yy,xx=np.where(clear[::4,::4]);xx=xx*4;yy=yy*4
    xy=np.column_stack((w.ox+(xx+.5)*w.res,w.oy+(yy+.5)*w.res))
    def scores(p):
        theta=p[:,2,None]+angles
        ex=p[:,0,None]+np.cos(theta)*rr;ey=p[:,1,None]+np.sin(theta)*rr
        gx=(ex-w.ox)/w.res-.5;gy=(ey-w.oy)/w.res-.5
        dd=map_coordinates(edt,[gy,gx],order=1,mode='constant',cval=.5)
        # Penalize beams that would cross an occupied mapped cell.
        mx=p[:,0,None]+np.cos(theta)*rr*.55;my=p[:,1,None]+np.sin(theta)*rr*.55
        ix,iy=w.to_cell(mx,my);ix=np.clip(ix,0,w.w-1);iy=np.clip(iy,0,w.h-1)
        return np.mean(np.minimum(dd,.30)**2,axis=1)+.018*np.mean(mapper.hit[iy,ix],axis=1)
    candidates=[]
    for th in np.linspace(-math.pi,math.pi,36,endpoint=False):
        poses=np.column_stack((xy,np.full(len(xy),th)));v=scores(poses)
        indices=np.argsort(v)[:4];candidates.extend(zip(v[indices],poses[indices]))
    seeds=[p for _,p in sorted(candidates,key=lambda x:x[0])[:12]]
    for d,da in [(.02,math.radians(2.5)),(.006,math.radians(.75)),(.002,math.radians(.25))]:
        offsets=np.array([(x*d,y*d,k*da) for x in range(-2,3) for y in range(-2,3) for k in range(-2,3)])
        poses=np.vstack([p+offsets for p in seeds])
        ix,iy=w.to_cell(poses[:,0],poses[:,1]);ok=(ix>=0)&(ix<w.w)&(iy>=0)&(iy<w.h)
        poses=poses[ok];ix,iy=w.to_cell(poses[:,0],poses[:,1]);poses=poses[free[iy,ix]]
        v=scores(poses);seeds=list(poses[np.argsort(v)[:8]])
    best=seeds[0].copy();best[2]=wrap(best[2]);return best,float(scores(best.reshape(1,3))[0])

def event2_full(record=True,seed=12):
    from fake_camera import Box
    w=World(str(LABS/'sim/worlds/event2.yaml'));boxes=load_boxes(str(LABS/'sim/worlds/event2_boxes.yaml'))
    s=Session('event2',w,(0.,0.,0.),boxes,record=record);s.mapper=Mapper(w)
    s.log('Mapping phase: lidar scan integration and camera tag survey')
    mapped=[];missing=[]
    # Reference-map scout route is intentionally used only for exploration.
    for tag in [1,3,5,7]:
        s.log(f'Explore and map worksite tag {tag}')
        det=approach(s,boxes,w,tag,True)
        if det is None:missing.append(tag);continue
        mapped.append(tag_box(det,s.feedback_pose()))
        # Rotate to broaden camera coverage and integrate full lidar views.
        yaw=s.heading()
        for k in range(1,5):s.rotate(wrap(yaw+k*math.pi/2))
    s.log('Mapping phase: return to start and save occupancy')
    mapping_return=s.nav((0.,0.),.125) and s.rotate(0.)
    s.mapper.active=False
    out=OUT/'event2';stats=s.mapper.save(out)
    (out/'observed_tags.json').write_text(json.dumps([{'id':min(t[0] for t in b.tags),'x_m':b.x,'y_m':b.y,'yaw_rad':b.yaw} for b in mapped],indent=2)+'\n')
    plan=World(str(out/'observed_map.yaml'))
    print('observed stats',stats,'mapped',len(mapped),flush=True)
    # Seeded placement samples a traversable observed location, independently of start.
    pl=Planner(plan,mapped,.17);yy,xx=np.where(pl.safe)
    xy=np.column_stack((plan.ox+(xx+.5)*plan.res,plan.oy+(yy+.5)*plan.res))
    xy=xy[np.linalg.norm(xy,axis=1)>.60]
    rng=np.random.default_rng(seed);hidden=np.array([*xy[rng.integers(len(xy))],rng.uniform(-math.pi,math.pi)])
    s.log(f'Random placement (seed {seed}); prior global pose discarded')
    r=s.r;r.d.qpos[r.adr]=hidden;r.d.qvel[:]=0;r.v=r.w=r.cmd_v=r.cmd_w=0
    mujoco.mj_forward(r.m,r.d);r.x,r.y,r.theta=hidden.tolist();s.settle(.30)
    hidden=np.array([r.x,r.y,r.theta])
    s.log('Global recovery: register lidar scan to saved map')
    ranges=w.cast(r.x,r.y,s.mapper.angles+r.theta,.04,4.)
    estimate,fitness=register_scan(s.mapper,ranges)
    err=distance(hidden[:2],estimate[:2]);heading_err=abs(math.degrees(wrap(hidden[2]-estimate[2])))
    print('hidden',hidden,'estimated',estimate,'err',err,heading_err,'fitness',fitness,flush=True)
    # Ideal local odometry sensor: relative displacement in the reset frame. It
    # supplies no absolute pose; the only global transform comes from scan matching.
    delta=estimate[2]-hidden[2];C=np.array([[math.cos(delta),-math.sin(delta)],[math.sin(delta),math.cos(delta)]])
    s.feedback=lambda: (* (estimate[:2]+C@(pos(r)-hidden[:2])),wrap(r.theta+delta))
    s.plan_world=plan;s.planning_boxes=mapped
    s.log(f'Recovered pose; error {100*err:.1f} cm / {heading_err:.1f} deg')
    s.settle(.8)
    failed=[]
    for tag in [1,3,5,7]:
        if tag in missing:failed.append(tag);continue
        s.log(f'Patrol: navigate to mapped tag {tag}')
        det=approach(s,mapped,plan,tag)
        if det is None:failed.append(tag);continue
        s.tags_order.append(tag);s.log(f'Camera verified tag {tag}; rotate 360°')
        yaw=s.heading()
        for k in range(1,9):s.rotate(wrap(yaw+k*math.pi/4))
    s.log('Patrol: return to original start using saved map')
    ret=s.nav((0.,0.),.125) and s.rotate(0.)
    ok=ret and s.tags_order==[1,3,5,7] and err<.10 and heading_err<10
    s.finish('Map, recovery, ordered patrol and return complete' if ok else 'Mission incomplete',{'controller':'offline MuJoCo; reference-map scout route with ideal pose for mapping; lidar occupancy integration; tag optical pose mapping; global scan registration; ideal relative odometry after relocation; planned against observed map','mapping_returned_to_start':mapping_return,'mapped_tag_ids':[min(k for k,_ in b.tags) for b in mapped],'placement_seed':seed,'random_pose_ground_truth':hidden.tolist(),'recovered_pose_estimate':estimate.tolist(),'recovery_position_error_cm':round(err*100,3),'recovery_heading_error_deg':round(heading_err,3),'scan_registration_score':fitness,'tags_observed_in_order':s.tags_order,'tags_not_completed':failed,'returned_to_start':ret,'full_mission_completed':ok,'SLAM_or_recovery_tested':'scan-matching recovery; not SLAM',**stats})

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('event',choices=['event3','event2','event1','event1-speed','event1-mapping','all'])
    parser.add_argument('--no-video',action='store_true')
    parser.add_argument('--seed',type=int,default=12,help='Event 2 random relocation seed')
    a=parser.parse_args();r=not a.no_video
    if a.event in ('event1','event1-speed','all'):event1_run(False,r)
    if a.event in ('event1','event1-mapping','all'):event1_run(True,r)
    if a.event in ('event2','all'):event2_full(r,a.seed)
    if a.event in ('event3','all'):warehouse_all(r)
if __name__=='__main__':main()
