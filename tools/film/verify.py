"""Decode the complete H.264 stream, extract a poster and review sample frames."""
from pathlib import Path
import subprocess
import imageio_ffmpeg as ff
from geometry import stl, ROOT, np

folder=ROOT/'public/concept'
file=folder/'mast.mp4'
assert ff.count_frames_and_secs(str(file))==(528,22.)
decoder=ff.read_frames(str(file))
info=next(decoder)
print(info)
decoder.close()
assert info['size']==(1600,900) and info['fps']==24 and info['codec']=='h264'
assert info['pix_fmt'].startswith('yuv420p')
raw=file.read_bytes()
assert 0<raw.index(b'moov')<raw.index(b'mdat')
print(file.stat().st_size,'bytes, fast start')
def run(*args):
    subprocess.run([ff.get_ffmpeg_exe(),'-hide_banner','-loglevel','error','-xerror','-y','-i',str(file),*args],check=True)
run('-f','null','-')
run('-ss','1.6','-frames:v','1','-q:v','2',str(folder/'poster.jpg'))
run('-vf',"select='eq(n,0)+eq(n,75)+eq(n,108)+eq(n,145)+eq(n,193)+eq(n,225)+eq(n,310)+eq(n,367)+eq(n,397)+eq(n,447)+eq(n,488)+eq(n,527)',scale=480:270,tile=3x4",'-frames:v','1','-q:v','2',str(Path(__file__).with_name('decoded.jpg')))
# Conservative visual clearance screen over the entire staged route.
# Include any STL facet whose XY box overlaps the swept body bounds.
mesh=stl('b787_10.stl')
overlap=((mesh[:,:,:2].min(1)<[15.30,-.35])&(mesh[:,:,:2].max(1)>[14.70,-4.75])).all(1)
assert mesh[overlap,:,2].min()>1.63
print('Aircraft facets overlapping storyboard envelope start above 1.63 m.')
