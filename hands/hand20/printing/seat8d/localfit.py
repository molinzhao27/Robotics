"""Quantify affected material, seat section clearances and unchanged attachment regions."""
import numpy as np
import cadquery as cq
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Pnt, gp_Dir, gp_Lin
from qualification.nail_retention.kit import P2_BREP_METROLOGY as P2, P4_C1_PRECISION_TRIAL as P4
from slim.mechanical_shell import box as slab

from audit8d import box, check, closest, material, NAIL, CAP
from exchange import load
from relief8d import STEP, Relief, nail_plan
from seat import volume


class Ray:
    def __init__(self, shape, axis='z'):
        self.i = IntCurvesFace_ShapeIntersector()
        self.i.Load(shape.wrapped,1e-7)
        self.axis = axis
        self.direction = gp_Dir(*np.eye(3)['xyz'.index(axis)])

    def __call__(self, x, p):
        xyz = (x,p,0.) if self.axis=='z' else (x,0.,p)
        self.i.Perform(gp_Lin(gp_Pnt(*map(float,xyz)),self.direction),-12.,40.)
        check(self.i.IsDone(),'section failed')
        return np.unique(np.round([self.i.WParameter(k+1) for k in range(self.i.NbPnt())],8))


def span(v):
    return dict(n=len(v), min=float(min(v)), median=float(np.median(v)), max=float(max(v)))


def lands(N, A, B, T):
    """Axial gaps at identical (X,Y) positions. Not a peel, pressure or compliance model."""
    x0,x1 = P2['x_range_mm']
    y0,y1 = P2['y_range_mm']
    p = Relief()
    window = slab(x0,x1,y0,y1,5.,6.)
    # A 1 mm-thick prism converts the exact XY outline common volume to area.
    corners = window.cut(nail_plan())
    off = volume(corners)['mm3'] if corners.Solids() else 0.
    check(0 <= off < 1., 'different P2 footprint')
    strip = (x1-x0)*p.shoulder_back_mm
    p2 = dict(x_mm=[x0,x1],y_mm=[y0,y1],nominal_mm2=P2['patch_area_mm2'],
              outside_native_plan_mm2=off, overlap_band_y_mm=[STEP-p.shoulder_back_mm,STEP],
              max_recessed_xy_mm2=strip, unchanged_xy_lower_mm2=P2['patch_area_mm2']-strip-off,
              declared_3d_mm=P2['nominal_brep_3d_mm'])
    ys = np.r_[np.linspace(y0,24.30,23),24.328,24.331,24.345,24.360,24.375,24.389,
               24.391,24.41,24.5,24.65,y1]
    patches = {'unchanged': [], 'shoulder': []}
    outside = []
    for x in np.linspace(x0,x1,21):
        for y in ys:
            n,a,b = N(x,y),A(x,y),B(x,y)
            if not len(n):
                outside.append([x,y])
                continue
            g0,g1 = n[0]-a[-1],n[0]-b[-1]
            check(min(g0,g1)>0, 'nonpositive axial gap')
            group = 'shoulder' if STEP-p.shoulder_back_mm<y<STEP else 'unchanged'
            if group == 'unchanged':
                check(abs(g0-g1)<.00001, 'changed P2 surface outside narrow band')
            patches[group].append([x,y,g0,g1])
    for key,rows in patches.items():
        data = np.array(rows)
        p2[key] = dict(before_z_mm=span(data[:,2]),after_z_mm=span(data[:,3]),
                       largest_z_change_mm=float(max(abs(data[:,3]-data[:,2]))),
                       highest_gap_witness_xy_before_after_mm=rows[int(data[:,3].argmax())])
    p2['grid_xy_without_nail'] = outside
    p4 = {}
    check(P4['recessed_screw_band_y_mm']==[14.35,20.55], 'screw band')
    for name, cy, w, length in [('P4a',13.625,8.60,.85),('P4b',21.10,5.20,.55)]:
        gaps = []
        for x in np.linspace(.40-w/2,.40+w/2,17):
            for y in np.linspace(cy-length/2,cy+length/2,7):
                a,b,t = A(x,y),B(x,y),T(x,y)
                check(len(t)>0 and abs(a[0]-b[0])<1e-6 and b[0]>t[-1],name+' land')
                gaps.append(b[0]-t[-1])
        p4[name] = dict(xy_mm=[.4,cy], size_mm=[w,length], nominal_area_mm2=w*length,
                        unchanged=True, vertical_air_mm=span(gaps))
    return dict(P2=p2,P4=p4, screw_band_y_mm=P4['recessed_screw_band_y_mm'])


def floor_measurements(stock, removed):
    # The intact outer rolled surface doubles back above the floor. Clip at Z 3.75
    # so the side of the open slot cannot be mistaken for the material below it.
    faces = [f for f in stock.Faces() if f.geomType()=='BSPLINE'
             and box(f)[0,2]<3.45 and box(f)[1,1]>25.]
    check(len(faces)==2, 'outer shell faces')
    outer = cq.Compound.makeCompound(faces)
    low = outer.intersect(slab(-10.,10.,22.,29.,2.,3.75))
    check(low.isValid() and low.Faces(), 'underside')
    floors = []
    for piece in removed.Solids():
        flat = [f for f in piece.Faces() if f.geomType()=='PLANE' and f.normalAt().z<-.9999]
        face = cq.Compound.makeCompound(flat)
        d = closest(piece, low)
        check(d['mm']>=.55, 'insufficient web at new cut')
        floors.append(dict(extent_mm=box(piece), cutter_bottom_z_mm=box(face)[0,2],
                           floor_to_lower_skin=d, floor_to_rolled_skin=closest(face,outer)))
    check(sum(len(x['extent_mm'])==2 for x in floors)==3,'relief inventory')
    # The untouched central lip is already closer to the outward-facing roll than the lower web.
    # A witness below every new cut is sufficient to bound the pre-existing minimum from above.
    ray = Ray(stock)
    x = 1.
    p0 = np.array([x,27.4999,ray(x,27.4999)[-1]])
    p1 = np.array([x,27.709,ray(x,27.709)[-1]])
    original = dict(mm=float(np.linalg.norm(p0-p1)), a_mm=p0, b_mm=p1)
    print("Uncut lip witness",original)
    check(abs(p0[2]-4.09)<1e-5 and all(item["floor_to_rolled_skin"]["mm"]>original["mm"]
          for item in floors),"roll witness")
    return floors, original


def run(j):
    stock,nail,cap,tip = j.native(CAP),j.native(NAIL),j.candidate(),load(j,'thumb_ip_tip')
    delta = stock.cut(cap)
    untouched = material(delta.intersect(slab(-20.,20.,0.,23.40,0.,12.)))
    check(untouched['solids']==0,'core interface changed')
    floors, prior_roll = floor_measurements(stock, delta)
    print('New floor minima', [r['floor_to_lower_skin']['mm'] for r in floors])
    trial = lands(Ray(nail),Ray(stock),Ray(cap),Ray(tip))
    print('Attachment regions',trial)
    A,B,N = (Ray(s,'y') for s in [stock,cap,nail])
    # At Z 4.32, each X ray exits PETG and later re-enters TPU at the distal lip.
    # Include both halves, through the overlap lobes and unchanged centre portion.
    samples=[]
    for x in np.linspace(-1.1,3.1,211):
        a,b,n = A(x,4.32),B(x,4.32),N(x,4.32)
        check(len(a)>=2 and len(b)>=2 and len(n)>0, 'incomplete tip section')
        samples.append([x,n[-1],a[-2],b[-2],b[-1]])
    xy = np.asarray(samples)
    before,after = xy[:,2]-xy[:,1],xy[:,3]-xy[:,1]
    check(min(before)<-.025 and min(after)>.02, 'tip profile')
    change=xy[:,3]-xy[:,2]
    section = dict(z_mm=4.32, columns=['x','nail_end_y','before_seat_y','after_seat_y','cap_outer_y'],
                   samples_mm=xy, old_axial_gap_mm=span(before), new_axial_gap_mm=span(after),
                   corrected_lobes_axial_gap_mm=span(after[before<0]),
                   max_local_opening_increase_mm=max(change), min_rim_y_mm=min(xy[:,4]-xy[:,3]),
                   apex_lead_mm=box(cap)[1,1]-box(nail)[1,1])
    print('Tip',section['old_axial_gap_mm']['min'],section['new_axial_gap_mm']['min'])
    # Compare the newly recessed zone against an exact cropped nail. The closest cuticle
    # gap is intentionally excluded only for these local measurements.
    local={}
    for name,lo,hi in [('cuticle',10.,13.),('shoulder',24.25,24.49),('distal',27.1,28.)]:
        part = nail.intersect(slab(-10.,10.,lo,hi,0.,12.))
        check(part.isValid() and part.Solids(),name+' section')
        local[name] = closest(part,cap)
        check(local[name]['mm']>.01, name+' contact')
    j.save('localfit',dict(floors=floors, original_center_to_roll=prior_roll, cut_in_core_span=untouched,
                           regions=local, lands=trial, distal_section=section))
