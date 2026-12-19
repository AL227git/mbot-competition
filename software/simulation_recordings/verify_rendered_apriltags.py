"""Independently decode selected actual recorded warehouse frames. Requires optional pupil-apriltags. Not part of the robot controller."""
from pathlib import Path
import subprocess, json, io
from PIL import Image
from pupil_apriltags import Detector
import numpy as np
d=Detector(families='tagCustom48h12',quad_decimate=1.0)
out=Path(__file__).resolve().parents[2]/'results/simulations/event3'
s=json.loads((out/'summary.json').read_text())
video=out/'event3-mujoco.mp4'; evidence=[]
for phase in s['phase_log']:
    name=phase['status']
    if name.startswith(('Raise fork with crate','Approach stack alignment','Withdraw fork from stack')):
        sim=phase['sim_s']+1.6
        t=sim/7.2
        pic=subprocess.check_output(['ffmpeg','-v','error','-ss',str(t),'-i',str(video),'-frames:v','1','-f','image2pipe','-vcodec','png','-'])
        im=Image.open(io.BytesIO(pic)).convert('L').crop((10,100,910,640))
        result=d.detect(np.array(im))
        markers=[{'id':int(x.tag_id),'hamming':int(x.hamming)} for x in result]
        print(name,round(t,2),markers,flush=True)
        if markers:evidence.append({'phase':name,'approx_video_s':round(t,2),'detected':markers})
(out/'rendered-tag-decode.json').write_text(json.dumps({'method':'Spot check actual H.264 frames from the MuJoCo overview camera, cropped to the 3D arena; independent AprilTag decoder; not mission perception','detections':evidence},indent=2)+'\n')
ids=sorted({m['id'] for e in evidence for m in e['detected'] if m['hamming']==0})
print('Unique zero-Hamming IDs:',ids,flush=True)
assert ids==list(range(1,9))
