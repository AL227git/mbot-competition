"""Generate and verify actual Custom48h12 marker textures, IDs 1–8.

Requires pupil-apriltags==1.0.4.post11, which bundles AprilTag 3 with
tagCustom48h12_create and apriltag_to_image. Uses the library's own codebook.
No handwritten look-alike marker patterns.
"""
from pathlib import Path
import ctypes as C
import json
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from pupil_apriltags import Detector
from pupil_apriltags.bindings import _ImageU8 as ImageU8
HERE=Path(__file__).resolve().parent
OUT=HERE/'apriltags'
def main():
    detector=Detector(families='tagCustom48h12',quad_decimate=1.0)
    lib=detector.libc
    lib.apriltag_to_image.restype=C.POINTER(ImageU8)
    lib.apriltag_to_image.argtypes=[C.c_void_p,C.c_uint32]
    lib.image_u8_destroy.argtypes=[C.POINTER(ImageU8)]
    family=detector.tag_families['tagCustom48h12']
    OUT.mkdir(exist_ok=True)
    verification=[]
    sheet=Image.new('RGB',(960,560),'#f6f5f0');d=ImageDraw.Draw(sheet)
    font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',30)
    d.text((32,22),'Custom48h12 • IDs 1–8',font=font,fill='#183849')
    for tag in range(1,9):
        ptr=lib.apriltag_to_image(family,tag)
        im=ptr.contents
        raw=np.ctypeslib.as_array(im.buf,(im.height,im.stride))[:,:im.width].copy()
        lib.image_u8_destroy(ptr)
        marker=Image.fromarray(raw).resize((200,200),Image.Resampling.NEAREST).convert('RGB')
        marker.save(OUT/f'tag{tag}.png')
        test=Image.new('L',(280,280),255);test.paste(marker.convert('L'),(40,40))
        detections=detector.detect(np.array(test))
        found=[int(x.tag_id) for x in detections]
        assert tag in found,(tag,found)
        verification.append({'expected_id':tag,'decoded_ids':found,'hamming':min(x.hamming for x in detections if x.tag_id==tag)})
        marker=marker.resize((152,152),Image.Resampling.NEAREST)
        x=38+((tag-1)%4)*232;y=84+((tag-1)//4)*225
        sheet.paste(marker,(x+24,y))
        d.text((x+100,y+160),f'ID {tag}',font=font,fill='#183849',anchor='mt')
    sheet.save(OUT/'tag-reference.png')
    (OUT/'verification.json').write_text(json.dumps({'family':'tagCustom48h12','generator':'AprilTag 3 via pupil-apriltags 1.0.4.post11','decode_test':'clean source image, white margin; not a rendered-world camera test','markers':verification},indent=2)+'\n')
    print('Decoded all 8 source markers:',verification)
if __name__=='__main__':main()
