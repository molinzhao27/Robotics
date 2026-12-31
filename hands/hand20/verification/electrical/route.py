"""Scratch two-layer routability trial. Reads the unrouted study, writes a copy. NOT a design."""
import sys
src,dst=sys.argv[1:]; txt=open(src).read().rstrip(); assert txt.endswith(")")
o=[]
def seg(net,layer,w,pts):
    for (a,b),(c,d) in zip(pts,pts[1:]):
        if abs(a-c)+abs(b-d)<1e-6: continue
        o.append(f'  (segment (start {a:.3f} {b:.3f}) (end {c:.3f} {d:.3f}) (width {w}) (layer "{layer}") (net {net}))')
def via(net,x,y): o.append(f'  (via (at {x:.3f} {y:.3f}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net {net}))')
B0,T0=85.625,66.375
for i in range(5):
    cx=84+8*i; dx={0:.8,4:-.8}.get(i,0); S,R,L1,L2=(4*i+k for k in (1,2,3,4))
    X=lambda v: cx+dx+v
    def low(v,y):  # J1..5 pad to shifted trunk
        return [(cx+v,B0),(cx+v,84.9),(X(v),84.9-abs(dx)),(X(v),y)]
    def top(v,y): return [(X(v),y),(X(v),67.1+abs(dx)),(cx+v,67.1),(cx+v,T0)]
    seg(S,"F.Cu",.6,low(-1.8,83.9)); seg(S,"F.Cu",.8,[(X(-1.8),83.9),(X(-1.8),76.6),(X(1.8),73.0),(X(1.8),68.1)]); seg(S,"F.Cu",.6,top(1.8,68.1))
    seg(R,"F.Cu",.6,low(-.6,81.8)); seg(R,"F.Cu",.6,top(.6,70.2))
    for y in (82.6,81.8): via(R,X(-.6),y)
    for y in (69.4,70.2): via(R,X(.6),y)
    if i<4: seg(R,"B.Cu",.8,[(X(-.6),81.8),(X(-.6),82.6),(X(2.8),82.6),(X(2.8),69.4),(X(.6),69.4),(X(.6),70.2)])
    else:   seg(R,"B.Cu",.8,[(X(-.6),81.8),(X(-.6),82.6),(X(-2.8),82.6),(X(-2.8),69.4),(X(.6),69.4),(X(.6),70.2)])
    seg(L2,"F.Cu",.2,low(1.8,81.0)); via(L2,X(1.8),81.0)
    seg(L2,"B.Cu",.2,[(X(1.8),81.0),(X(.71),79.91),(X(.71),76.21),(X(-1.41),74.09)]); via(L2,X(-1.41),74.09)
    seg(L2,"F.Cu",.2,[(X(-1.41),74.09),(X(-1.8),73.7)]+top(-1.8,73.7)[1:])
    seg(L1,"F.Cu",.2,low(.6,80.5)); seg(L1,"F.Cu",.2,[(X(.6),80.5),(X(1.41),79.69),(X(1.41),75.51)]); via(L1,X(1.41),75.51)
    seg(L1,"B.Cu",.2,[(X(1.41),75.51),(X(-.71),73.39)]); via(L1,X(-.71),73.39)
    seg(L1,"F.Cu",.2,[(X(-.71),73.39),(X(-.6),73.28)]+top(-.6,73.28)[1:])
txt=txt[:-1].replace("UNROUTED","ROUTE TRIAL")
open(dst,"w").write(txt+"\n".join(o)+"\n)\n")
# clearance of copper to the four 5 mm hardware reservations
import re,math
m=9e9
for a,b,c,d,w in re.findall(r'segment \(start (\S+) (\S+)\) \(end (\S+) (\S+)\) \(width (\S+)\)',"\n".join(o)):
    a,b,c,d,w=map(float,(a,b,c,d,w))
    for hx in (80,120):
        for hy in (71,81):
            l=(c-a)**2+(d-b)**2; t=max(0,min(1,((hx-a)*(c-a)+(hy-b)*(d-b))/l)) if l else 0
            m=min(m,math.hypot(a+t*(c-a)-hx,b+t*(d-b)-hy)-w/2)
print(f"min copper-to-hole-centre {m:.3f} mm (reservation radius 2.5); hole edge gap {m-1.2:.3f}")
