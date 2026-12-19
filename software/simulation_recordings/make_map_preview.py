"""Generate the README preview from measured MuJoCo trajectories and saved maps."""
from pathlib import Path
import csv, json, math, tempfile
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml
from record_simulations import OUT, HERE, warehouse

ROOT=OUT.parent
BG='#102b3b'; CARD='#1b3e50'; TEXT='#f5f4ec'; MUTE='#bdd4d9'; TEAL='#0b9c98'; GOLD='#e99832'
fontpath='/usr/share/fonts/truetype/dejavu/DejaVuSans'
def font(n,b=False):return ImageFont.truetype(fontpath+('-Bold.ttf' if b else '.ttf'),n)
def label(d,xy,s,n=24,c=TEXT,b=False):d.text(xy,s,font=font(n,b),fill=c)
def circle(d,x,y,c,r=8):d.ellipse((x-r,y-r,x+r,y+r),fill=c,outline='#fff8df',width=2)
def raster_panel(im,d,name,box,map_path,meta_path,observed,desc):
    x,y,w,h=box
    d.rounded_rectangle((x,y,x+w,y+h),radius=16,fill=CARD)
    label(d,(x+22,y+18),name,30,b=True)
    label(d,(x+22,y+60),desc,20,MUTE)
    meta=yaml.safe_load(Path(meta_path).read_text());res=meta['resolution'];ox,oy=meta['origin'][:2]
    if observed:
        img=Image.open(map_path).convert('RGB');arr=np.asarray(img)
    else:
        gray=np.asarray(Image.open(map_path).convert('L'))
        arr=np.full((*gray.shape,3),[88,112,124],dtype=np.uint8);arr[gray>230]=[241,235,211];arr[gray<90]=[16,42,58]
        img=Image.fromarray(arr)
    hh,ww=arr.shape[:2]
    dirs={'Event 1 • mapping':'event1-mapping','Event 2 • mapping + recovery + patrol':'event2','Event 3 • warehouse':'event3'}
    directory=OUT/dirs[name];rows=list(csv.DictReader((directory/'trajectory.csv').open()))
    path=np.array([(float(r['x_m']),float(r['y_m'])) for r in rows])
    px=(path[:,0]-ox)/res;py=hh-(path[:,1]-oy)/res
    # crop tightly around observed arena and route, excluding the large unknown border.
    if observed:
        known=np.any(arr!=[88,112,124],axis=2);ys,xs=np.where(known)
        a=max(0,int(min(xs.min(),px.min()))-4);b=max(0,int(min(ys.min(),py.min()))-4)
        c=min(ww,int(max(xs.max(),px.max()))+5);e=min(hh,int(max(ys.max(),py.max()))+5)
    else:
        # warehouse YAML is already tightly cropped.
        a,b,c,e=0,0,ww,hh
    img=img.crop((a,b,c,e));sx=min((w-46)/(c-a),(h-118)/(e-b))
    size=(int((c-a)*sx),int((e-b)*sx));img=img.resize(size,Image.Resampling.NEAREST)
    ix=x+(w-size[0])//2;iy=y+95+(h-118-size[1])//2;im.paste(img,(ix,iy))
    def project(xv,yv):return (ix+((xv-ox)/res-a)*sx,iy+(hh-(yv-oy)/res-b)*sx)
    pts=[project(*p) for p in path]
    if dirs[name]=='event2':
        j=next(i for i,r in enumerate(rows) if 'Random placement' in r['phase'])
        d.line(pts[:j],fill=GOLD,width=4,joint='curve');d.line(pts[j:],fill=TEAL,width=5,joint='curve')
        circle(d,*pts[j],GOLD,9)
        for tag in json.loads((directory/'observed_tags.json').read_text()):
            tx,ty=project(tag['x_m'],tag['y_m']);circle(d,tx,ty,'#a54be2',10);label(d,(tx+11,ty-14),str(tag['id']),19,'#132c38',True)
    else:d.line(pts,fill=TEAL,width=5,joint='curve')
    circle(d,*pts[0],'#4a83d9');circle(d,*pts[-1],'#da443a',6)
    return

def main():
    im=Image.new('RGB',(1680,1110),BG);d=ImageDraw.Draw(im)
    label(d,(32,25),'MBOT | MuJoCo map and mission preview',44,b=True)
    label(d,(33,83),'Observed lidar occupancy and executed physics traces • solver measurements, not competition score',23,MUTE)
    raster_panel(im,d,'Event 1 • mapping',(28,130,794,444),OUT/'event1-mapping/observed_map.png',OUT/'event1-mapping/observed_map.yaml',True,'165 scans • 29.58 s route • 0.70 cm return')
    with tempfile.TemporaryDirectory() as tmp:
        warehouse.write(tmp);tmp=Path(tmp)
        meta=yaml.safe_load((tmp/'map.yaml').read_text())
        raster_panel(im,d,'Event 3 • warehouse',(838,130,814,444),tmp/meta['image'],tmp/'map.yaml',False,'Reference arena + measured path • all four stacks verified')
    raster_panel(im,d,'Event 2 • mapping + recovery + patrol',(28,592,1624,444),OUT/'event2/observed_map.png',OUT/'event2/observed_map.yaml',True,'850 scans • random relocation • tags 1 → 3 → 5 → 7 • return to start')
    x=38
    for color,word in [('#f1ebd3','Free'),('#102a3a','Wall'),('#58707c','Unknown'),(GOLD,'Survey / relocation'),(TEAL,'Executed patrol / path'),('#4a83d9','Start'),('#da443a','End')]:
        d.rectangle((x,1062,x+22,1084),fill=color,outline=MUTE);label(d,(x+30,1060),word,20);x+=int(d.textlength(word,font=font(20)))+65
    im.save(ROOT/'maps-preview.png')
if __name__=='__main__':main()
