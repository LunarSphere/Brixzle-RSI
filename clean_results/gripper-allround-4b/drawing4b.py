"""Dimension the outer wing and a bridge in the same local CAD frame as the trials."""
import time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
from matplotlib.lines import Line2D

from study4b import FUNNEL, directory, save
from build4b import CHOICE, C, fork

INK = '#153548'
BLUE = '#a2d6e6'
ORANGE = '#cf5128'
GREEN = '#00756e'


def dimension(ax, a, b, text, offset, color=INK):
    ax.annotate('', xy=a, xytext=b,
                arrowprops=dict(arrowstyle='<->',lw=1.2,color=color,shrinkA=0,shrinkB=0))
    x,y = ((a[i]+b[i])/2 + offset[i] for i in (0,1))
    ax.text(x,y,text,color=color,ha='center',va='center',fontsize=10,weight='bold',
            bbox=dict(pad=1,facecolor='white',edgecolor='none',alpha=.9))


def drawing(out):
    f = CHOICE
    fig,(a,b) = plt.subplots(1,2,figsize=(13,6.5))
    fig.subplots_adjust(left=.045,right=.975,top=.78,bottom=.17,wspace=.15)
    fig.text(.045,.92,'4B    /    Fork fit and withdrawal',fontsize=22,color=INK,weight='bold')
    fig.text(.045,.858,'Nominal geometry in mm     •     +X points toward the long end of the spine     •     Mirror at the opposite wing',color=INK,fontsize=12)
    for ax,title in [(a,'01     Plan at one crest'),(b,'02     End view through the loaded crest')]:
        ax.set_aspect('equal')
        ax.set_title(title,loc='left',color=INK,fontsize=14,pad=13,weight='bold')
        ax.axis('off')
    left,right = FUNNEL.offsets(28)
    lo,hi = FUNNEL.offsets(FUNNEL.inner)
    a.add_patch(Polygon([(-14,17),(3.5,17),(3.5,28),(right,28),(hi,FUNNEL.inner),
                         (lo,FUNNEL.inner),(left,28),(-14,28)],facecolor=BLUE,edgecolor=INK))
    a.plot([0,0],[17,32],ls='--',color=INK,lw=1)
    for x,col in [(0,ORANGE),(-f.stroke,GREEN)]:
        a.add_patch(Rectangle((x-f.width/2,f.tip),f.width,32-f.tip,
                              edgecolor=col,facecolor=col,alpha=.8))
    for x in (lo,hi):
        a.plot([x,x],[19,FUNNEL.inner],color=INK,lw=.8)
    for x in (left,right):
        a.plot([x,x],[28,30.5],color=INK,lw=.8)
    dimension(a,(lo,19.4),(hi,19.4),f'{hi-lo:.1f} root',(0,0))
    dimension(a,(left,30),(right,30),f'{right-left:.1f} mouth',(0,0))
    dimension(a,(2,28),(2,FUNNEL.inner),f'{28-FUNNEL.inner:.1f}',(0,0))
    dimension(a,(-f.stroke,23.2),(0,23.2),f'{f.stroke:.1f} slide',(0,0),GREEN)
    a.text(-13.6,26.7,'Wing',color=INK,fontsize=11)
    a.text(.45,17.7,'Crest',color=INK,fontsize=10)
    a.set(xlim=(-14.5,4),ylim=(16.7,32.5))
    with fork(f):
        polygons = C.yoke_parts(f.width,f.height)[1:5]
    def lower(y):
        return C.tip_z(y,f.width)
    # Section at the outer X edge of the plate, where the underside contacts it.
    for shift in [0,-11]:
        y0,y1 = 19,28
        b.add_patch(Polygon([(y0,lower(y0)+shift),(y1,lower(y1)+shift),
                             (y1,lower(y1)+2+shift),(y0,lower(y0)+2+shift)],
                            facecolor=BLUE,edgecolor=INK))
    for dz,color,alpha in [(0,ORANGE,.85),(-C.SLACK,GREEN,.55)]:
        for poly in polygons:
            b.add_patch(Polygon([(y,z+dz) for y,z in list(poly.exterior.coords)],
                                facecolor=color,edgecolor=color,alpha=alpha))
    dimension(b,(20,lower(20)),(20,lower(20)-11),'11 pitch',(0,0))
    dimension(b,(f.tip,63),(28,63),f'{28-f.tip:.1f}',(0,.75))
    dimension(b,(33.5,lower(32)),(33.5,lower(32)-C.SLACK),'4 down',(.5,0),GREEN)
    b.text(20.3,59.3,'Upper',color=INK,fontsize=10)
    b.text(22.5,43,'Lower course',color=INK,fontsize=10)
    b.set(xlim=(17.5,36),ylim=(41.5,66))
    fig.legend([Line2D([0],[0],color=c,lw=6) for c in [ORANGE,GREEN]],
               ['Loaded toe','Unloaded position or entry slot'],loc='lower left',
               bbox_to_anchor=(.04,.07),frameon=False,ncol=2,fontsize=11)
    fig.text(.045,.045,'Support the brick first. Lower the fork 4 mm, reverse 6.4 mm along −X, then lift out. Check all four toes.',fontsize=11,color=INK)
    fig.savefig(out/'fit.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    folder = directory('drawing')
    t = time.monotonic()
    drawing(folder)
    save(folder/'timing.json',dict(seconds=time.monotonic()-t))
