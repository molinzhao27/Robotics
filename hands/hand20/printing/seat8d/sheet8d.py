"""Paired engineering sections from registered solids with equal units on both axes."""
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D
import numpy as np

from audit8d import CAP, NAIL, read, check, sha
from localfit import Ray
from relief8d import STEP, Relief


def run(j):
    fit=read(j.proof/'localfit.json')
    seat=read(j.proof/'seat.json')
    art=fit['distal_section']
    xy=np.asarray(art['samples_mm'])
    x,nail,old,new,rim=xy.T
    shift=Relief().shoulder_back_mm
    # Independent Z rays at a wing where neither vertical step is interrupted by the arch.
    ys=np.sort(np.r_[np.linspace(23.48,25.08,131),
                     [k+e for k in (STEP-shift,STEP) for e in (-2e-5,2e-5)]])
    ys=ys[np.abs(ys-STEP)>1e-6]
    ys=ys[np.abs(ys-STEP+shift)>1e-6]
    section=[]
    for s in (j.native(NAIL),j.native(CAP),j.candidate()):
        line=Ray(s)
        hits=[line(5.70,y) for y in ys]
        check(all(len(z)==2 for z in hits), 'wing section')
        section.append(np.stack(hits))
    n,a,b=section
    ink='#152f3e'
    muted='#46606d'
    edge='#347476'
    cap='#a7d4cf'
    petg='#f3d7a3'
    nail_edge='#9c7439'
    red='#c83526'
    green='#006658'
    matplotlib.rcParams.update({'font.family':'DejaVu Sans','axes.unicode_minus':True,
                                 'svg.hashsalt':'plate-8d','font.size':10})
    fig=plt.figure(figsize=(15.5,10.5),facecolor='white')
    def label(x,y,text,size=11,color=ink,bold=False,align='left'):
        fig.text(x,y,text,fontsize=size,color=color,ha=align,va='center',
                 weight='bold' if bold else 'regular')
    def rule(y):
        fig.add_artist(Line2D([.043,.957],[y,y],transform=fig.transFigure,color='#bacace',lw=.8))
    def chart(bounds,xl,yl,xlabel,ylabel,xt,yt):
        ax=fig.add_axes(bounds)
        ax.set_aspect('equal',adjustable='box')
        ax.set_xlim(*xl)
        ax.set_ylim(*yl)
        ax.set_xticks(xt)
        ax.set_yticks(yt)
        ax.xaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter('%.1f'))
        ax.yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter('%.1f'))
        ax.tick_params(length=3,colors=muted,labelsize=9)
        for e in ax.spines.values():
            e.set_color('#90a8ae')
        ax.set_xlabel(xlabel,fontsize=9,color=muted,labelpad=3)
        ax.set_ylabel(ylabel,fontsize=9,color=muted,labelpad=8)
        return ax
    label(.043,.96,'HAND20    /    R120 L8    /    OPTIONAL PLATE 443    /    8d',11,muted,True)
    label(.957,.96,'THUMB IP FRAME     •     mm     •     DRY FIT ONLY',10,muted,True,'right')
    label(.043,.913,'How the TPU cap clears the unchanged thumbnail',23,ink,True)
    label(.043,.872,'The sections use the same joint position and scale in each column. Colours identify materials.',11,muted)
    for k,(text,c) in enumerate([('PETG nail',petg),('TPU cap',cap),('Conflict',red)]):
        xx=.694+.092*k
        fig.add_artist(Rectangle((xx,.865),.014,.015,transform=fig.transFigure,color=c))
        label(xx+.020,.872,text,10)
    rule(.846)
    label(.043,.809,'A     Original pair',16,ink,True)
    label(.524,.809,'B     Relieved cap',16,ink,True)
    label(.043,.775,'Distal lip   /   Z = 4.32',11,muted,True)
    label(.524,.775,'Distal lip   /   Z = 4.32',11,muted,True)
    for k,(left,wall) in enumerate(((.043,old),(.524,new))):
        ax=chart([left+.045,.636,.384,.12],(-1.1,3.1),(27.02,27.81),
                 'X  (mm)','Y  (mm)',np.arange(-1,3.1,.5),[27.1,27.4,27.7])
        ax.fill_between(x,wall,rim,color=cap,lw=0)
        ax.fill_between(x,26.8,nail,color=petg,lw=0)
        ax.plot(x,wall,color=edge,lw=1.1)
        ax.plot(x,nail,color=nail_edge,lw=1.1)
        if k==0:
            ax.fill_between(x,nail,wall,where=wall<nail,interpolate=True,color=red,lw=1.2,zorder=3)
            for xx in (.2,1.8):
                ax.annotate('',xy=(xx,27.398),xytext=(xx,27.7),
                            arrowprops=dict(arrowstyle='-|>',color=red,lw=1.3))
        else:
            ax.plot(x,old,color='#566771',ls=(0,(4,3)),lw=.95)
            ax.text(1,27.67,'Dashed line shows the original wall',ha='center',va='center',color=ink,fontsize=9)
    label(.043,.567,'Two solid overlaps total %.5f mm³.'%read(j.proof/'baseline.json')['native_common']['mm3'],12,red,True)
    label(.524,.567,'Both pockets clear the free edge.',12,green,True)
    label(.043,.539,'The wall crosses the nail by up to %.3f mm along Y here.'%(-art['old_axial_gap_mm']['min']),11,muted)
    label(.524,.539,'Smallest sampled gap along Y at the former overlaps     %.4f mm.'%art['corrected_lobes_axial_gap_mm']['min'],11,muted)
    rule(.507)
    for k,(left,wall) in enumerate(((.043,a),(.524,b))):
        label(left,.473,'Hidden shoulder   /   X = +5.70',11,muted,True)
        ax=chart([left+.045,.197,.230,.247],(23.48,25.08),(3.94,5.18),
                 'Y  (mm)','Z  (mm)',[23.6,24.,24.4,24.8],[4.,4.3,4.6,4.9,5.1])
        ax.fill_between(ys,n[:,0],n[:,1],color=petg,lw=0)
        ax.fill_between(ys,wall[:,0],wall[:,1],color=cap,lw=0)
        ax.plot(ys,wall[:,1],color=edge,lw=1.3)
        ax.plot(ys,n[:,0],color=nail_edge,lw=1.3)
        if k==0:
            ax.plot([STEP]*2,[4.23,4.85],color=red,lw=3,solid_capstyle='butt')
            label(left+.294,.403,'Shared wall',12,red,True)
            label(left+.294,.359,'%.3f mm² of faces'%seat['former_coincident_skin']['area_mm2'],10)
            label(left+.294,.334,'touch even after',10)
            label(left+.294,.309,'the tip is relieved.',10)
            label(left+.294,.255,'The overlap volume',10,muted)
            label(left+.294,.230,'alone misses this.',10,muted)
        else:
            ax.annotate('',xy=(STEP-shift,4.55),xytext=(STEP-.38,4.55),
                        arrowprops=dict(arrowstyle='-|>',color=green,lw=1.3))
            ax.annotate('',xy=(STEP,4.55),xytext=(STEP+.32,4.55),
                        arrowprops=dict(arrowstyle='-|>',color=green,lw=1.3))
            label(left+.294,.403,'%.3f mm relief'%shift,12,green,True)
            label(left+.294,.359,'The step moves',10)
            label(left+.294,.334,'toward the joint.',10)
            label(left+.294,.286,'The original floor',10,muted)
            label(left+.294,.261,'stays intact below',10,muted)
            label(left+.294,.236,'Z = 4.15 mm.',10,muted)
    rule(.122)
    label(.043,.085,'Smallest dry gap anywhere on the pair     %.4f mm at the cuticle'%seat['exact']['closest']['mm'],13,ink,True)
    label(.043,.049,'This is nominal CAD clearance. Check bare parts before any tape. Adhesion, print variation and powered use remain on hold.',11,muted)
    files=[]
    for ext in ('svg','png'):
        path=j.out/('comparison.'+ext)
        fig.savefig(path,dpi=150,metadata={'Date':None} if ext=='svg' else {'Software':'HAND20 engineering sections'})
        files.append(path)
    plt.close(fig)
    j.save('drawing',dict(paths={f.name:sha(f) for f in files},source='stock and trial BReps',
                          wing_x_mm=5.7, wing_y_mm=ys, nail_z_mm=n, prior_z_mm=a, corrected_z_mm=b))
