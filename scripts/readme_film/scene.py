"""Draws the pictures of the film at the top of README.md with Blender's Cycles:

    python scene.py ASSETS MOTION FOLDER [--size 960x540] [--samples 20] [--frames 0:203:1]

ASSETS has a folder for each material from ambientCG (CC0) that `make.py` names, MOTION is what
`motion` writes. The drive, the ways, and the room below the sign are from there; the rest here
is only looks. Needs `pip install bpy==5.3.1`.
"""
import argparse, bisect, json, math, os, random, time

import bpy
from mathutils import Matrix, Vector

args = argparse.ArgumentParser()
args.add_argument('assets'); args.add_argument('motion'); args.add_argument('folder')
args.add_argument('--size', default='960x540'); args.add_argument('--samples', type=int, default=20)
args.add_argument('--frames', default='::')
args = args.parse_args()
A = args.assets.rstrip('/') + '/'
MOTION = json.load(open(args.motion))
FPS = 15
random.seed(4)
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
STOREY, RAMP, EDGE, L, D, TOP = 2.5, 14.2, 8.0, 25.0, 12.0, 6.6
FALL = STOREY / RAMP

def tex(name, size=2.0, tint=None, rough=None, bump=0.6, dirt=0.0, own=False, metal=0.0):
    m = bpy.data.materials.new(name); m.use_nodes = True
    t = m.node_tree; b = t.nodes['Principled BSDF']; new = t.nodes.new; link = t.links.new
    co = new('ShaderNodeTexCoord'); geo = new('ShaderNodeNewGeometry')
    mp = new('ShaderNodeMapping'); mp.inputs['Scale'].default_value = (1/size,)*3
    link(co.outputs['Object'] if own else geo.outputs['Position'], mp.inputs['Vector'])
    def img(kind, data):
        p = f'{A}{name}/{name}_1K-JPG_{kind}.jpg'
        if not os.path.exists(p): return None
        n = new('ShaderNodeTexImage'); n.image = bpy.data.images.load(p, check_existing=True)
        n.projection = 'BOX'; n.projection_blend = 0.2
        if data: n.image.colorspace_settings.name = 'Non-Color'
        link(mp.outputs[0], n.inputs[0]); return n
    c = img('Color', False).outputs[0]
    if tint:
        x = new('ShaderNodeMix'); x.data_type = 'RGBA'; x.blend_type = 'MULTIPLY'; x.inputs[0].default_value = 1
        x.inputs[7].default_value = (*tint, 1); link(c, x.inputs[6]); c = x.outputs[2]
    if dirt:
        ns = new('ShaderNodeTexNoise'); ns.inputs['Scale'].default_value = 0.55; ns.inputs['Detail'].default_value = 9
        link(geo.outputs['Position'], ns.inputs['Vector'])
        r = new('ShaderNodeMapRange'); r.inputs[1].default_value = 0.35; r.inputs[2].default_value = 0.7
        r.inputs[3].default_value = 1 - dirt; r.inputs[4].default_value = 1.05; link(ns.outputs[0], r.inputs[0])
        x = new('ShaderNodeMix'); x.data_type = 'RGBA'; x.blend_type = 'MULTIPLY'; x.inputs[0].default_value = 1
        link(c, x.inputs[6]); link(r.outputs[0], x.inputs[7]); c = x.outputs[2]
    link(c, b.inputs['Base Color'])
    g = img('Roughness', True)
    if g:
        r = new('ShaderNodeMath'); r.operation = 'MULTIPLY_ADD'; k = rough or (1.0, 0.0)
        r.inputs[1].default_value, r.inputs[2].default_value = k; link(g.outputs[0], r.inputs[0]); link(r.outputs[0], b.inputs['Roughness'])
    n = img('NormalGL', True)
    if n:
        # Box projection has no tangent of its own: use it as height, softly.
        s = new('ShaderNodeBump'); s.inputs['Strength'].default_value = bump * 0.35; s.inputs['Distance'].default_value = 0.01
        link(n.outputs[0], s.inputs['Height']); link(s.outputs[0], b.inputs['Normal'])
    b.inputs['Metallic'].default_value = metal
    return m

def plain(name, color, rough=0.5, metal=0.0, coat=0.0, glow=0.0, trans=0.0):
    m = bpy.data.materials.new(name); m.use_nodes = True; b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*color, 1); b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal; b.inputs['Coat Weight'].default_value = coat
    b.inputs['Transmission Weight'].default_value = trans
    if glow: b.inputs['Emission Color'].default_value = (*color, 1); b.inputs['Emission Strength'].default_value = glow
    return m

FLOOR = tex('Concrete034', 3.2, (.62,.61,.59), (0.55, 0.12), .5, dirt=.35)
SLAB = tex('Concrete034', 2.4, (.72,.71,.69), (0.8, 0.1), .7, dirt=.25)
WALL = tex('PaintedPlaster017', 2.6, (.86,.87,.86), (1,0), 1, dirt=.12)
LOWER = tex('PaintedPlaster017', 2.6, (.16,.25,.30), (.8,0), 1, dirt=.2)
ROOF = tex('CorrugatedSteel005', 2.5, (.8,.82,.85), (1,.1), .5, metal=.6)
BOX = [tex('Cardboard004', 1.1, t, (1,0), .6, own=True) for t in ((1,1,1),(.86,.8,.74),(1.05,.96,.86))]
WOOD = tex('Planks037A', 1.6, (1.9,1.6,1.25), (1,0), 1, own=True)
STEEL = plain('steel', (.32,.33,.35), .38, .9)
BLUE = plain('rackblue', (.02,.09,.28), .42, 0, .2)
ORANGE = plain('rackorange', (.72,.16,.015), .42, 0, .2)
YELLOW = plain('yellow', (.75,.44,.02), .45, 0, .1)
BLACK = plain('black', (.012,.012,.014), .5)
TAPE = plain('tape', (.55,.42,.25), .25)
WRAP = plain('label', (.85,.85,.83), .6)

def mesh(name, v, f, m, bevel=0.0, smooth=False):
    d = bpy.data.meshes.new(name); d.from_pydata(v, [], f); d.update(); o = bpy.data.objects.new(name, d)
    sc.collection.objects.link(o); d.materials.append(m)
    if bevel:
        b = o.modifiers.new('b', 'BEVEL'); b.width = bevel; b.segments = 3; b.limit_method = 'ANGLE'
    if smooth: d.polygons.foreach_set('use_smooth', [True]*len(d.polygons))
    return o
F = [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
def block(a, b, m, bevel=0.0, turn=0.0, tilt=0.0):
    c = [(a[k]+b[k])/2 for k in range(3)]; h = [(b[k]-a[k])/2 for k in range(3)]
    v = [(x*h[0],y*h[1],z*h[2]) for z in (-1,1) for x,y in ((-1,-1),(1,-1),(1,1),(-1,1))]
    o = mesh('block', v, F, m, bevel); o.location = c; o.rotation_euler = (0, tilt, turn); return o
def rod(a, b, r, m, n=16):
    a, b = Vector(a), Vector(b); d = b - a
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=d.length, vertices=n, location=(a+b)/2)
    o = bpy.context.object; o.rotation_mode = 'QUATERNION'; o.rotation_quaternion = d.to_track_quat('Z', 'Y')
    o.data.materials.append(m); o.data.polygons.foreach_set('use_smooth', [True]*len(o.data.polygons))
    o.modifiers.new('s','EDGE_SPLIT'); return o
def ramp_z(x): return STOREY*(1-(x-EDGE)/RAMP)

# The shell, with skylights in the roof.
block((-.2,-.2,-.2),(L+.2,D+.2,0), FLOOR)
for a, b in (((-.2,-.2),(0,D+.2)),((L,-.2),(L+.2,D+.2)),((0,-.2),(L,0)),((0,D),(L,D+.2))):
    block((*a,1.2),(*b,TOP), WALL); block((*a,0),(*b,1.2), LOWER)
    
for y in range(0, 12, 3):   # roof strips and skylights between
    block((-.2,y-.2,TOP),(L+.2,y+1.9,TOP+.1), ROOF)
block((-.2,11.8,TOP),(L+.2,12.2,TOP+.1), ROOF)
for x in range(0, 26, 5):
    if x % 10 == 0: block((x-1.1,0,TOP+.02),(x+1.1,12,TOP+.12), ROOF)
for x in (2.5,7.5,12.5,17.5,22.5):  # trusses
    for z in (TOP-.08,TOP-.75): block((x-.05,0,z-.05),(x+.05,D,z+.05), STEEL)
    for k in range(12): rod((x,k,TOP-.75 if k%2 else TOP-.08),(x,k+1,TOP-.08 if k%2 else TOP-.75),.022,STEEL,8)
# Upper storey on columns, its edge marked.
block((0,0,STOREY-.2),(EDGE,D,STOREY), SLAB)
block((EDGE-.02,0,STOREY-.24),(EDGE+.03,D,STOREY-.02), STEEL)
for y in (.35,3.35,8.65,11.65): block((EDGE-.32,y-.1,0),(EDGE-.12,y+.1,STOREY-.2), STEEL, .01)
for (y0,y1,z0,z1) in ((0,5.4,0,2.3),(6.6,D,0,2.3),(3.4,8.6,STOREY,5.0)): block((5,y0,z0),(5.15,y1,z1), WALL)
# Ramps.
for y0, y1 in ((1,3),(9,11)):
    e = EDGE + RAMP
    v = [(EDGE,y0,STOREY),(e,y0,0),(e,y1,0),(EDGE,y1,STOREY),(EDGE,y0,STOREY-.2),(e-.2/FALL,y0,0),(e-.2/FALL,y1,0),(EDGE,y1,STOREY-.2)]
    mesh('ramp', v, [(0,1,2,3),(7,6,5,4),(0,4,5,1),(2,6,7,3),(0,3,7,4),(1,5,6,2)], SLAB)
    for y in (y0+.05,y1-.12):
        v = [(EDGE,y,STOREY+.004),(e,y,.004),(e,y+.07,.004),(EDGE,y+.07,STOREY+.004)]; mesh('line', v, [(0,1,2,3)], YELLOW)
    for y in (y0-.03,y1+.03):   # railing beside the ramp
        for k in range(11):
            x = EDGE + 1.18*k; rod((x,y,ramp_z(x)-.15),(x,y,ramp_z(x)+1.0),.02,YELLOW)
        for h in (1.0,.52): rod((EDGE,y,STOREY+h),(EDGE+11.8,y,ramp_z(EDGE+11.8)+h),.02,YELLOW)
    for k in range(3): block((EDGE+3.2*k+3,y0+.1,0),(EDGE+3.2*k+3.14,y0+.24,ramp_z(EDGE+3.2*k+3.14)-.2), STEEL); block((EDGE+3.2*k+3,y1-.24,0),(EDGE+3.2*k+3.14,y1-.1,ramp_z(EDGE+3.2*k+3.14)-.2), STEEL)
for y0, y1 in ((0,1),(3,9),(11,12)):   # and along the edge above
    n = max(1, round((y1-y0)/1.2))
    for k in range(n+1): y = y0+(y1-y0)*k/n; rod((EDGE-.06,y,STOREY),(EDGE-.06,y,STOREY+1.05),.02,YELLOW)
    for h in (1.05,.55): rod((EDGE-.06,y0,STOREY+h),(EDGE-.06,y1,STOREY+h),.02,YELLOW)

def carton(x, y, z, w, d, h, turn):
    o = block((x-w/2,y-d/2,z),(x+w/2,y+d/2,z+h), random.choice(BOX), .006, turn)
    for a, b in (((-w/2-.001,-.025,-h/2-.0),(w/2+.001,.025,h/2+.001)),):
        t = block(a, b, TAPE); t.parent = o
    if random.random() < .7:
        for s in (-1,1):
            q = block((.05*w,s*(d/2+.0005)-.0006,-.1*h),(.42*w,s*(d/2+.0005)+.0006,.3*h), WRAP); q.parent = o
    return o
def pallet(x, y, z, turn=0, w=1.2, d=.8):
    parts = [((-w/2,-d/2+k*(d-.1)/6,.1),(w/2,-d/2+k*(d-.1)/6+.1,.12)) for k in range(7)]
    parts += [((-w/2+.0,s-.05,0),(w/2,s+.05,.1)) for s in (-d/2+.05,0,d/2-.05)]
    R = Matrix.Rotation(turn, 4, 'Z')
    for a, b in parts:
        o = block(a, b, WOOD, .003); o.matrix_world = Matrix.Translation((x,y,z)) @ R @ o.matrix_basis
def load(x, y, z, rows, turn=0, fill=1.0):
    pallet(x, y, z, turn); R = Matrix.Rotation(turn, 3, 'Z')
    for r in range(rows):
        for i in range(3):
            for j in range(2):
                if r == rows-1 and random.random() > fill: continue
                p = R @ Vector(((i-1)*.39,(j-.5)*.39,0)); carton(x+p.x,y+p.y,z+.121+r*.3,.375,.375,.29,turn+random.uniform(-.03,.03))
def rack(x0, y0, x1, y1, levels):
    top = levels[-1]+1.1
    for x in (x0,x1):
        for y in (y0,y1): block((x-.05,y-.05,0),(x+.05,y+.05,top), BLUE, .004)
        for k in range(int(top/.6)): rod((x,y0,.2+.6*k),(x,y1,.2+.6*k+.5),.014,BLUE,8)
    for z in levels:
        if z > .2:
            for y in (y0,y1): block((x0,y-.03,z-.12),(x1,y+.03,z), ORANGE, .004)
        n = round((x1-x0)/1.4)
        for k in range(n): load(x0+(k+.5)*(x1-x0)/n,(y0+y1)/2,z,random.choice((1,2,2)),fill=.6)
# In the hall: racks, and pallets by the way, all as in `motion`.
rack(14.2,5.0,17.0,6.0,[.02,1.7,3.2]); rack(10.8,5.0,13.6,6.0,[.02,1.7,3.2])
for x, y, z, rows, turn, fill in ((19.6,7.4,0,2,0,.7),(18.2,7.5,0,2,.02,.5),(24.3,6.4,0,2,1.57,.6),
                                  (2.0,2.2,STOREY,2,0,1),(3.3,10.4,STOREY,2,0,.5),(6.6,5.0,STOREY,2,1.57,.6)):
    load(x,y,z,rows,turn,fill)
# Lines on the floor.
for a, b in (((9,3.55),(24,3.63)),((9,8.4),(19.5,8.48))): block((*a,.001),(*b,.004), YELLOW)
# A low sign over the ramp, read from both sides.
sx, sz = 14.5, ramp_z(14.5)+.42
block((sx,.95,sz),(sx+.05,3.05,sz+.42), plain('sign',(.78,.05,.03),.35,0,.4), .01)
for x, turn in ((sx+.056,math.pi/2),(sx-.006,-math.pi/2)):
    bpy.ops.object.text_add(location=(x,2.0,sz+.21), rotation=(math.pi/2,0,turn)); t = bpy.context.object
    t.data.body = 'MAX  0.4 m'; t.data.size = .3; t.data.align_x = 'CENTER'; t.data.align_y = 'CENTER'; t.data.extrude = .001
    t.data.materials.append(WRAP)
for y in (1.2,2.8): rod((sx+.02,y,sz+.42),(sx+.02,y,TOP),.008,STEEL,8)
# Lamps.
LAMP = plain('lamp',(1,.93,.82),.5,glow=14)
for x in (10,15,20):
    for y in (4.2,8.0):
        block((x-.6,y-.07,TOP-.98),(x+.6,y+.07,TOP-.9), STEEL,.005); block((x-.57,y-.05,TOP-.985),(x+.57,y+.05,TOP-.98), LAMP)
for y in (3,9): block((2.2,y-.05,STOREY-.25),(3.4,y+.05,STOREY-.21), LAMP)

# The robot: four legs, 0.6 m long, 0.3 m wide, 0.5 m high. `motion` works out where its body
# goes; where it puts its feet is made up here, so that they stand still while they carry it.
HIP, REACH, BONE, STAND = .2, .135, .185, .285   # where the legs begin, and how long and high they are
FOOT = .022
LEGS = [(sx,sy) for sx in (1,-1) for sy in (1,-1)]
def robot():
    root = bpy.data.objects.new('robot', None); sc.collection.objects.link(root)
    WHITE = plain('shell',(.80,.81,.82),.3,0,.6); DARK = plain('dark',(.018,.02,.024),.38,.2,.3)
    GLASS = plain('glass',(.008,.008,.01),.06,0,1); GLOW = plain('glow',(.03,.45,1),.3,glow=14); RUB = tex('Rubber004',.2,(.5,.5,.5),own=True)
    parts = []
    def turned(profile, m, squash=1.0, n=48):
        """Round a line down from its beginning: (radius, how far down)."""
        v = [(r*math.cos(2*math.pi*k/n),squash*r*math.sin(2*math.pi*k/n),-h) for r,h in profile for k in range(n)]
        f = [(i*n+(k+1)%n,i*n+k,(i+1)*n+k,(i+1)*n+(k+1)%n) for i in range(len(profile)-1) for k in range(n)]
        f += [tuple(range(n)), tuple(reversed([(len(profile)-1)*n+k for k in range(n)]))]
        o = mesh('turned', v, f, m, 0, True); o.modifiers.new('e','EDGE_SPLIT').split_angle = .7; return o
    def hull(a, b, m, bevel):
        o = block(a, b, m, bevel); o.modifiers['b'].segments = 6; o.data.polygons.foreach_set('use_smooth',[True]*len(o.data.polygons)); parts.append(o); return o
    def across(x, y0, y1, z, r, m):
        o = rod((x,y0,z),(x,y1,z),r,m,48); e = o.modifiers.new('b','BEVEL'); e.width = .006; e.segments = 3; return o
    z = STAND
    hull((-.235,-.082,z-.045),(.235,.082,z+.05), DARK, .03)
    hull((-.215,-.088,z+.0),(.2,.088,z+.068), WHITE, .028)
    for s in (-1,1): hull((-.15,s*.0885-.0012,z+.014),(.15,s*.0885+.0012,z+.02), GLOW, .001)
    hull((-.12,-.05,z+.062),(.06,.05,z+.076), DARK, .006)
    # The head: a dark window with cameras, and a ring of light.
    hull((.19,-.066,z-.022),(.285,.066,z+.062), WHITE, .026)
    hull((.268,-.052,z-.008),(.29,.052,z+.048), GLASS, .012)
    for s in (-1,1):
        parts.append(rod((.285,s*.028,z+.026),(.2925,s*.028,z+.026),.0115,plain('lens',(.02,.03,.06),.05,.4,1)))
    hull((.2895,-.022,z+.001),(.2915,.022,z+.005), GLOW, .0008)
    # The lidar on its mast.
    for r, h0, h1, m in ((.036,z+.07,z+.088,DARK),(.05,z+.088,z+.098,DARK),(.046,z+.098,z+.15,GLASS),(.05,z+.15,z+.17,DARK),(.0465,z+.1,z+.103,GLOW)):
        o = rod((.1,0,h0),(.1,0,h1),r,m,64); parts.append(o)
    legs = []
    for sx, sy in LEGS:
        o = across(sx*HIP, sy*.078, sy*.112, z, .046, DARK); parts.append(o)
        # The thigh hangs from its hip, the shank from its knee.
        thigh = turned([(.020,-.040),(.036,-.030),(.044,-.012),(.045,.01),(.038,.05),(.030,.11),(.026,.155),(.025,.185),(.018,.206)], WHITE, .62)
        for a in (across(0,-.034,.034,0,.034,DARK), across(0,-.024,.024,-BONE,.021,DARK)): a.parent = thigh
        shank = turned([(.012,-.014),(.018,-.004),(.0185,.012),(.014,.06),(.011,.12),(.0105,BONE-FOOT)], DARK, .8)
        bpy.ops.mesh.primitive_uv_sphere_add(radius=FOOT, segments=32, ring_count=16, location=(0,0,-BONE)); ball = bpy.context.object
        ball.data.materials.append(RUB); ball.data.polygons.foreach_set('use_smooth',[True]*len(ball.data.polygons)); ball.parent = shank
        legs.append((thigh, shank))
    for o in parts: o.parent = root
    return root, legs
ROBOT, PARTS = robot()

# The way that it follows, on the ground.
WAY = plain('way',(.02,.35,1),.4,glow=3.2); RED = plain('red',(1,.03,.015),.4,glow=5)
way = mesh('way', [(0,0,-9),(1,0,-9),(0,1,-9)], [(0,1,2)], WAY)
GAUGE = [block((sx+.02,1.12+q,sz-.012),(sx+.055,1.12+q+w,sz+.004), RED) for q, w in ((0,1.76),)]
GAUGE += [rod((sx+.09,2.62,ramp_z(sx+.09)),(sx+.09,2.62,sz),.007,RED,12)]
GAUGE += [block((sx+.05,2.62-.09,z-.005),(sx+.13,2.62+.09,z+.005), RED) for z in (ramp_z(sx+.09)+.008,)]
def smooth(points):
    out = []
    for k in range(len(points)):
        near = points[max(0,k-5):k+6]; out.append(Vector([sum(p[i] for p in near)/len(near) for i in range(3)]))
    return out
WAYS = [(w['step'], smooth(w['points'])) for w in MOTION['ways']]

# Where the robot is at a time of the drive, between the steps.
STEPS = MOTION['steps']; DT = STEPS[1][0]
def at(t):
    k = max(0, min(len(STEPS)-2, int(t/DT))); q = min(1, max(0, t/DT-k)); a, b = STEPS[k], STEPS[k+1]
    turn = (b[4]-a[4]+math.pi) % (2*math.pi) - math.pi
    return Vector([a[i]+q*(b[i]-a[i]) for i in (1,2,3)]), a[4]+q*turn, k
def ground(x, y, z):
    """Under the robot's feet while its body is about at height z."""
    if EDGE < x < EDGE+RAMP and (.8 < y < 3.2 or 8.8 < y < 11.2): return ramp_z(x)
    return STOREY if x <= EDGE and z > 1.2 else 0.0
def body(t):
    """Middle on the ground, and axes: as steep as the ground from the front to the hind feet."""
    p, yaw, _ = at(t); c, s = math.cos(yaw), math.sin(yaw)
    f, h = (ground(p.x+q*HIP*c, p.y+q*HIP*s, p.z) for q in (1,-1))
    x = Vector((2*HIP*c,2*HIP*s,f-h)).normalized(); y = Vector((-s,c,0)); return Vector((p.x,p.y,(f+h)/2)), x, y, x.cross(y)
# A trot: two feet across from each other carry it, the others swing. A round of that for every so
# many metres that the feet go, whether ahead or in a turn.
ROUND, CARRY, LIFT = .44, .54, .065
def under(t, leg):
    p, x, y, _ = body(t); q = p+x*(LEGS[leg][0]*(HIP+.01))+y*(LEGS[leg][1]*REACH); q.z = ground(q.x,q.y,p.z); return q
BEATS = [0.0]
for k in range(len(STEPS)-1):
    BEATS.append(BEATS[-1]+max((under((k+1)*DT,n)-under(k*DT,n)).length for n in range(4))/ROUND)
def beat(t): k = max(0,min(len(BEATS)-2,int(t/DT))); return BEATS[k]+min(1,max(0,t/DT-k))*(BEATS[k+1]-BEATS[k])
def when(b):
    k = max(1,min(len(BEATS)-1,bisect.bisect_left(BEATS,b))); a, c = BEATS[k-1], BEATS[k]
    return DT*(k-1+(min(1,max(0,(b-a)/(c-a))) if c > a else 0))
def feet(t):
    brisk = min(1,(beat(t+.25)-beat(t-.25))/.25); out = []
    for n, (sx,sy) in enumerate(LEGS):
        b = beat(t)+(0 if sx == sy else .5); whole = math.floor(b); q = b-whole; off = b-beat(t)
        stands = lambda i: under(when(i+CARRY/2-off), n)   # below the hip when half its time there is over
        p = stands(whole)
        if q > CARRY:
            q = (q-CARRY)/(1-CARRY); p = p.lerp(stands(whole+1), q*q*(3-2*q)); p.z = max(p.z,ground(p.x,p.y,at(t)[0].z))+LIFT*brisk*math.sin(math.pi*q)
        out.append(p)
    return out
def far_feet(t, film):
    """Seen from far away and much faster than it is: only the look of a trot."""
    p, x, y, _ = body(t); out = []
    for n, (sx,sy) in enumerate(LEGS):
        q = (2.4*film+(0 if sx == sy else .5))%1; f = under(t,n)
        if q < CARRY: f = f+x*(.11-.22*q/CARRY)
        else: q = (q-CARRY)/(1-CARRY); f = f+x*(.22*q-.11)+Vector((0,0,LIFT*math.sin(math.pi*q)))
        out.append(f)
    return out
def hang(o, a, b, side):
    """Put a limb there: from a to b, with its axle along `side`."""
    down = (a-b).normalized(); x = side.cross(down).normalized(); y = down.cross(x)
    o.matrix_world = Matrix.Translation(a) @ Matrix((x,y,down)).transposed().to_4x4()
def place(t, wide=1, film=None):
    p, x, y, n = body(t); k = at(t)[2]
    p = p+n*.006*math.sin(4*math.pi*beat(t))
    ROBOT.matrix_world = Matrix.Translation(p) @ Matrix((x,y,n)).transposed().to_4x4()
    for (sx,sy), foot, (thigh, shank) in zip(LEGS, feet(t) if film is None else far_feet(t,film), PARTS):
        hip = p+x*(sx*HIP)+y*(sy*REACH)+n*STAND; foot = foot+Vector((0,0,FOOT)); d = foot-hip
        long = min(d.length,1.995*BONE); d.normalize()
        back = (-x-d*(-x).dot(d)).normalized(); knee = hip+d*long/2+back*math.sqrt(BONE**2-long**2/4)
        hang(thigh, hip, knee, y); hang(shank, knee, hip+d*long, y)
    points = [w for s, w in WAYS if s <= k][-1]
    near = min(range(len(points)), key=lambda i: (points[i]-p).length)
    left = points[near+3:]
    v, f = [], []
    for i, q in enumerate(left):
        d = left[min(i+1,len(left)-1)]-left[max(0,i-1)]; s = Vector((-d.y,d.x,0)).normalized()*.022*wide
        up = Vector((0,0,.008)); v += [q-s+up, q+s+up]
        if i: f.append((2*i-2,2*i-1,2*i+1,2*i))
    way.data.clear_geometry(); way.data.from_pydata(v, [], f)
    return p

# Daylight through the skylights.
w = bpy.data.worlds.new('w'); sc.world = w; w.use_nodes = True
b = w.node_tree.nodes['Background']; b.inputs[0].default_value = (.60,.76,1,1); b.inputs[1].default_value = 3.0
s = bpy.data.lights.new('sun','SUN'); s.energy = 26; s.angle = .009; s.color = (1,.88,.70)
so = bpy.data.objects.new('sun', s); sc.collection.objects.link(so); so.rotation_euler = (math.radians(-31),math.radians(24),0)
for y in range(0,9,3):   # light portals make it converge
    p = bpy.data.lights.new('p','AREA'); p.shape = 'RECTANGLE'; p.size = L; p.size_y = 1.1; p.cycles.is_portal = True
    o = bpy.data.objects.new('p', p); sc.collection.objects.link(o); o.location = (L/2,y+2.35,TOP-.01)

cam = bpy.data.cameras.new('c'); co = bpy.data.objects.new('c', cam); sc.collection.objects.link(co); sc.camera = co
BACK = MOTION['ways'][1]['step']*DT   # when it turns back
END = STEPS[-1][0]
def ease(q): q = min(1, max(0, q)); return q*q*(3-2*q)
# Seconds of film, the time of the drive from and to, and the camera: where, at what, lens.
def climb(q, p): return p+Vector((1.6-.15*q,.5,.52)), p+Vector((-4.2,.22,.4)), 22
def stopped(q, p): return Vector((17.4-.12*q,2.8,1.42)), Vector((14.55,1.9,1.2)), 22
def round_(q, p):
    e = ease(q); return Vector((24.4,11.55,5.6)), Vector((17.3-.9*e,5.2+.8*e,-.6+1.0*e)), 15.5
def there(q, p): return Vector((5.45,7.35+.12*q,STOREY+.78)), Vector((10,8.15,STOREY-.12)), 18
SHOTS = [(3.6,9.4,15.6,climb),(3.4,20.2,BACK+1.0,stopped),(4.4,BACK+1.0,END-9,round_),(2.6,END-6.2,END,there)]
def frame(k):
    t = k/FPS
    for long, a, b, view in SHOTS:
        if t < long-1e-6: break
        t -= long
    q = t/long; p = place(a+q*(b-a), 2 if view is round_ else 1, k/FPS if view is round_ else None); eye, to, lens = view(q, p)
    for o in GAUGE: o.hide_render = view is not stopped or q < .12
    co.location = eye; co.rotation_euler = (to-eye).to_track_quat('-Z','Y').to_euler(); cam.lens = lens
    cam.dof.use_dof = view in (climb, stopped, there); cam.dof.aperture_fstop = 4; cam.dof.focus_distance = (p-eye).length
FRAMES = round(sum(s[0] for s in SHOTS)*FPS)

sc.render.engine = 'CYCLES'; c = sc.cycles; c.device = 'CPU'; c.samples = args.samples; c.use_denoising = True; c.denoiser = 'OPENIMAGEDENOISE'
c.use_adaptive_sampling = True; c.adaptive_threshold = .03; c.max_bounces = 7; c.diffuse_bounces = 4; c.sample_clamp_indirect = 6; c.caustics_reflective = c.caustics_refractive = False
sc.render.resolution_x, sc.render.resolution_y = map(int, args.size.split('x')); sc.render.use_persistent_data = True; sc.render.threads_mode = 'AUTO'
sc.view_settings.view_transform = 'AgX'; sc.view_settings.look = 'AgX - Medium High Contrast'; sc.view_settings.exposure = .45
sc.render.image_settings.file_format = 'PNG'
os.makedirs(args.folder, exist_ok=True)
# For the captions: pictures, and how much faster than the drive.
json.dump([[round(s[0]*FPS), (s[2]-s[1])/s[0]] for s in SHOTS], open(args.folder+'/shots.json','w'))
for k in range(FRAMES)[slice(*(int(n) if n else None for n in args.frames.split(':')))]:
    path = os.path.abspath(f'{args.folder}/{k:04d}.png')
    if os.path.exists(path): continue
    frame(k); t = time.time(); sc.render.filepath = path; bpy.ops.render.render(write_still=True)
    print(f'frame {k} of {FRAMES}: {time.time()-t:.1f} s', flush=True)
