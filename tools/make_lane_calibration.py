import argparse
from pathlib import Path
p=argparse.ArgumentParser(description="384x216 raw image: measured ground rectangle TL TR BR BL. Fixed camera pose required.")
p.add_argument("--points",nargs=8,type=float,required=True)
p.add_argument("--output",default="lane_calibration.yml")
a=p.parse_args()
points=list(zip(a.points[::2],a.points[1::2]))
if any(not(0<=x<=383 and 0<=y<=215) for x,y in points): p.error("Points must be inside 384x216")
cross=[]
for i in range(4):
    x,y=points[i];u,v=points[(i+1)%4];r,s=points[(i+2)%4]
    cross.append((u-x)*(s-v)-(v-y)*(r-u))
if not(all(c>0 for c in cross) or all(c<0 for c in cross)): p.error("Rectangle must be convex and ordered TL TR BR BL")
text="%YAML:1.0\nsource_points: [ "+", ".join(str(v) for v in a.points)+" ]\n"
Path(a.output).write_text(text)
print("Written",a.output,"; activate only after checking preview, by copying to Pi /tmp/lane_calibration.yml")
