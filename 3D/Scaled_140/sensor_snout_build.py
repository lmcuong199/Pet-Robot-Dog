import trimesh, numpy as np, os
from trimesh.transformations import rotation_matrix

# Paths are relative to this script, so the repo works on any machine.
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'ENCLOSURE_top.stl')  # dome this script modifies
OUT = HERE                                     # where the STLs/previews are written

# ---------------- PARAMETERS ----------------
TILT   = np.radians(20)     # downward aim
Zc     = 50.0               # mount centre height
X0     = 56.5               # wall anchor X (just inside outer 57.75)
PROUD  = 8.0                # pad protrusion along normal
# sensor (HC-SR04)
TR_DIA = 16.6               # transducer hole dia
TR_SP  = 26.0               # transducer centre spacing (=> y=+-13)
BRD_W  = 45.0; BRD_H = 20.0
# screws
PILOT  = 1.5               # M2 self-tap pilot
CLEAR  = 2.3               # M2 clearance
SY, SZ = 13.0, 16.0         # screw positions (y=+-13, z=+-16)

def box(ext, tf=None):
    m = trimesh.creation.box(extents=ext)
    if tf is not None: m.apply_transform(tf)
    return m
def cyl(r, h, tf=None):
    m = trimesh.creation.cylinder(radius=r, height=h, sections=48)
    if tf is not None: m.apply_transform(tf)
    return m
def T(x,y,z):
    m=np.eye(4); m[:3,3]=[x,y,z]; return m
def U(parts):  return trimesh.boolean.union(parts, engine='manifold')
def D(a,b):    return trimesh.boolean.difference([a]+b, engine='manifold')

# local frame -> world:  local x = normal(out+down), y = world Y, z = up-ish
n = np.array([np.cos(TILT), 0, -np.sin(TILT)])
u = np.array([0,1.0,0])
w = np.array([np.sin(TILT), 0, np.cos(TILT)])
M = np.eye(4); M[:3,0]=n; M[:3,1]=u; M[:3,2]=w; M[:3,3]=[X0,0,Zc]
def L(x,y,z):                 # a translation in LOCAL frame expressed as world tf
    return M @ T(x,y,z)

# ---- axis helpers: cylinder default axis = Z. rotate to local-x then place ----
def cyl_localx(r, h, cx, y, z):
    # cylinder centred at local (cx,y,z), axis along local x
    tf = L(cx,y,z) @ rotation_matrix(np.radians(90),[0,1,0])
    return cyl(r,h,tf)

# ================= PAD (union into dome) =================
# pad block: local x in [-10,+PROUD], y +-18, z +-20
pad = box((10+PROUD, 36, 40), L((-10+PROUD)/2, 0, 0))
# pilots (blind, from face x=PROUD inward 7mm)
pilots=[]
for sy in (-SY,SY):
    for sz in (-SZ,SZ):
        pilots.append(cyl_localx(PILOT/2, 7.2, PROUD-7.2/2+0.01, sy, sz))
pad = D(pad, pilots)

dome = trimesh.load(SRC)
dome_mod = U([dome, pad])          # union pad
# re-cut pilots after union (union may fill them) + wire pass-through slot
recut = [cyl_localx(PILOT/2, 7.2, PROUD-7.2/2+0.01, sy, sz)
         for sy in (-SY,SY) for sz in (-SZ,SZ)]
# wire slot: through wall+pad, local x from -8 (inside cavity) to +PROUD, y +-9, z +-6
recut.append(box((PROUD+8, 18, 12), L((PROUD-8)/2, 0, 0)))
dome_mod = D(dome_mod, recut)

# ================= SPEAKER MOUNT (top-firing, Ø28 speaker) =================
SPK_C   = np.array([-32.0, 0.0])   # grille centre (over existing left grille)
SPK_DIA = 28.0                     # speaker outer dia
RING_ID = SPK_DIA + 0.8            # ring inner (speaker slip fit)
RING_W  = 2.0                      # ring wall
RING_H  = 5.0                      # ring depth
GRILLE_R= 12.0                     # grille pattern radius (Ø24)
HOLE_D  = 3.0; HOLE_PITCH = 5.0

# find roof inner/outer Z at a SOLID spot (Y=15, clear of the existing grille band)
secYs = dome.section(plane_origin=[0,15,0], plane_normal=[0,1,0])
segs=[]
for e in secYs.entities:
    p=e.points
    for i in range(len(p)-1): segs.append((secYs.vertices[p[i]],secYs.vertices[p[i+1]]))
def z_cross_at_X(xv):
    zs=[]
    for a,b in segs:
        if (a[0]-xv)*(b[0]-xv)<=0 and a[0]!=b[0]:
            t=(xv-a[0])/(b[0]-a[0]); zs.append(a[2]+t*(b[2]-a[2]))
    return sorted(zs)
zc = z_cross_at_X(SPK_C[0])
z_out, z_in = zc[-1], zc[-2]     # roof outer(top), inner(under)
print(f'roof at X={SPK_C[0]},Y=15: crossings={np.round(zc,1)} -> inner z={z_in:.1f} outer z={z_out:.1f}')

# retaining ring on interior underside; top overlaps roof by 0.5 for a solid bond
ring_top = z_in + 0.5
ring_cz  = ring_top - RING_H/2
ring = D(cyl((RING_ID+2*RING_W)/2, RING_H, T(SPK_C[0],SPK_C[1], ring_cz)),
         [cyl(RING_ID/2, RING_H+0.4, T(SPK_C[0],SPK_C[1], ring_cz))])
dome_mod = U([dome_mod, ring])

# grille: grid of Ø3 holes within radius 12, through roof
holes=[]
r=GRILLE_R
xs=np.arange(-r, r+0.1, HOLE_PITCH)
for gx in xs:
    for gy in np.arange(-r, r+0.1, HOLE_PITCH):
        if gx*gx+gy*gy <= (r-1)**2:
            holes.append(cyl(HOLE_D/2, 12.0, T(SPK_C[0]+gx, SPK_C[1]+gy, z_out)))
dome_mod = D(dome_mod, holes)
print('speaker grille holes cut:', len(holes))

# ================= SNOUT =================
FL0, FL1 = PROUD, PROUD+5.0         # flange x-range (5mm = board standoff)
SH1 = PROUD+20.0                    # shroud front outer x
FW  = SH1-2.5                       # front wall inner x
# flange plate
flange = box((FL1-FL0, 51, 38), L((FL0+FL1)/2, 0, 0))
# shroud outer tube
shroud = box((SH1-FL1, 51, 27), L((FL1+SH1)/2, 0, 0))
snout = U([flange, shroud])
cuts=[]
# inner cavity (holds board) from flange front to front-wall inner
cuts.append(box((FW-FL1+0.02, 46, 22), L((FL1+FW)/2, 0, 0)))
# flange wiring window
cuts.append(box((FL1-FL0+0.1, 40, 22), L((FL0+FL1)/2, 0, 0)))
# transducer holes
for sy in (-TR_SP/2, TR_SP/2):
    cuts.append(cyl_localx(TR_DIA/2, 6.0, SH1-3+0.01, sy, 0))
# open bottom (remove bottom wall, leave side walls |y|>23)
cuts.append(box((SH1-FL1, 46, 4), L((FL1+SH1)/2, 0, -13.5)))
# screw clearance holes through flange
for sy in (-SY,SY):
    for sz in (-SZ,SZ):
        cuts.append(cyl_localx(CLEAR/2, FL1-FL0+0.2, (FL0+FL1)/2, sy, sz))
snout = D(snout, cuts)

# ================= EXPORT =================
os.makedirs(OUT, exist_ok=True)
dome_mod.export(OUT+'/ENCLOSURE_top_SENSOR.stl')
snout.export(OUT+'/sensor_snout.stl')
print('dome watertight:', dome_mod.is_watertight, 'vol', round(dome_mod.volume/1000,1),'cm3')
print('snout watertight:', snout.is_watertight, 'vol', round(snout.volume/1000,1),'cm3',
      'faces', len(snout.faces))
print('snout bbox extents', np.round(snout.extents,1))

# ================= PREVIEW RENDER =================
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
def add(ax, mesh, color, alpha=1.0):
    ax.add_collection3d(Poly3DCollection(mesh.vertices[mesh.faces], alpha=alpha,
        facecolor=color, edgecolor='k', linewidths=0.05))
views=[('iso',(22,-55)),('side_Y+',(6,-90)),('front_+X',(6,0)),('top',(88,-90))]
fig=plt.figure(figsize=(16,11))
for i,(nm,(el,az)) in enumerate(views):
    ax=fig.add_subplot(2,2,i+1,projection='3d')
    add(ax, dome_mod, 'lightsteelblue', 0.55)
    add(ax, snout, 'salmon', 1.0)
    ax.set_xlim(-60,75); ax.set_ylim(-60,60); ax.set_zlim(20,85)
    ax.set_box_aspect((135,120,65)); ax.view_init(el,az)
    ax.set_title(nm); ax.set_xlabel('X'); ax.set_ylabel('Y')
plt.tight_layout(); plt.savefig(OUT+'/snout_assembly.png',dpi=72)
print('rendered assembly')

# snout alone, both sides
fig=plt.figure(figsize=(14,6))
for i,(nm,(el,az)) in enumerate([('snout front',(8,-2)),('snout back/iso',(20,150)),('snout side',(6,-90))]):
    ax=fig.add_subplot(1,3,i+1,projection='3d')
    add(ax, snout,'salmon',1.0)
    e=snout.extents; c=snout.centroid
    ax.set_box_aspect((e[0],e[1],e[2])); ax.view_init(el,az)
    ax.set_title(nm)
plt.tight_layout(); plt.savefig(OUT+'/snout_only.png',dpi=80)
print('rendered snout')

# ---- CROSS SECTION at local y=0 (world plane through mount, normal=u) ----
plt.figure(figsize=(9,9))
for mesh,col in [(dome_mod,'b'),(snout,'r')]:
    sec = mesh.section(plane_origin=[X0,0,Zc], plane_normal=list(u))
    if sec is None: continue
    V=sec.vertices
    # express in local coords (x=out, z=up)
    rel=V-np.array([X0,0,Zc])
    lx=rel@n; lz=rel@w
    for e in sec.entities:
        p=e.points
        plt.plot(lx[p],lz[p],col+'-',lw=1)
# overlay PCB (board back at flange front x=FL1, 1.5 thick, 20 tall) and pins (11mm back)
import matplotlib.patches as mp
ax=plt.gca()
ax.add_patch(mp.Rectangle((FL1,-10),1.5,20,fc='green',alpha=.4,label='PCB'))
ax.add_patch(mp.Rectangle((24,-8),3.0,16,fc='gray',alpha=.4,label='transducers'))
ax.add_patch(mp.Rectangle((FL1-11,-2),11,4,fc='orange',alpha=.4,label='rear pins 11mm'))
plt.axvline(PROUD,color='k',ls=':',lw=.7); plt.text(PROUD,22,'pad face',fontsize=8)
plt.axvline(0,color='gray',ls=':',lw=.5); plt.text(0,22,'wall',fontsize=8)
plt.gca().set_aspect('equal'); plt.grid(True,alpha=.3); plt.legend(fontsize=8)
plt.title('Cross-section (local x=forward/out, z=up)  blue=dome  red=snout')
plt.xlabel('local x (mm, along beam)'); plt.ylabel('local z (mm)')
plt.savefig(OUT+'/snout_section.png',dpi=90)
print('rendered section')

# ---- SPEAKER views: dome top (grille) + bottom (ring) ----
fig=plt.figure(figsize=(14,6))
for i,(nm,(el,az)) in enumerate([('dome TOP (grille)',(88,-90)),('dome UNDERSIDE (ring)',(-70,-90)),('iso top',(35,-60))]):
    ax=fig.add_subplot(1,3,i+1,projection='3d')
    add(ax, dome_mod,'lightsteelblue',1.0)
    ax.set_xlim(-60,60); ax.set_ylim(-45,45); ax.set_zlim(20,85)
    ax.set_box_aspect((115,88,60)); ax.view_init(el,az); ax.set_title(nm)
    ax.set_xlabel('X'); ax.set_ylabel('Y')
plt.tight_layout(); plt.savefig(OUT+'/speaker_mount.png',dpi=75)
print('rendered speaker views')
