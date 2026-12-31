"""Draws the pictures of the film at the top of README.md with Blender's Cycles:

    python scene.py ASSETS MOTION FOLDER [--size 960x540] [--samples 20] [--frames 0:300:1]

ASSETS has a folder for each material from ambientCG (CC0) that `make.py` names, MOTION is what
`motion` writes: where the body, the feet, the joints of the arm, the doors and the box are, and
the walls of the building. The rest here is only looks. Needs `pip install bpy==5.3.1`.
"""
import argparse, json, math, os, random, time

import bpy
from mathutils import Matrix, Quaternion, Vector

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
STOREY, EDGE, L, D, TOP = 2.5, 8.0, 25.0, 12.0, 6.6
BLOCKS = {name: (a, b) for name, a, b in MOTION['blocks']}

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
METAL = plain('metal',(.62,.64,.66),.28,1)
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
for y0, y1 in ((0,5.4),(6.6,D)): block((5,y0,0),(5.15,y1,2.3), WALL)
# The stairs, with a yellow edge on each step, and railings.
steps = [BLOCKS[str(k)] for k in range(1,99) if str(k) in BLOCKS]
Y0, Y1 = steps[0][0][1], steps[0][1][1]
for a, b in steps:
    block(a, b, SLAB); block((b[0]-.045,a[1]+.02,b[2]-.001),(b[0]+.003,b[1]-.02,b[2]+.003), YELLOW)
foot, slope = steps[0][1], (steps[-1][1][2]-steps[0][1][2])/(steps[0][1][0]-steps[-1][1][0])
def stair_z(x): return foot[2]+(foot[0]-x)*slope
for y in (Y0-.04,Y1+.04):
    for k in range(8): x = EDGE+.02+(foot[0]-.1-EDGE)*k/7; rod((x,y,stair_z(x)-.25),(x,y,stair_z(x)+.95),.018,STEEL)
    for h, r, m in ((.95,.024,WOOD),(.5,.012,STEEL),(.2,.012,STEEL)): rod((EDGE,y,stair_z(EDGE)+h),(foot[0]-.05,y,stair_z(foot[0]-.05)+h),r,m)
S0, S1 = BLOCKS['shaft, south'][0][1], BLOCKS['shaft, north'][1][1]
for y0, y1 in ((0,S0),(S1,Y0),(Y1,D)):   # and along the edge above
    n = max(1, round((y1-y0)/1.2))
    for k in range(n+1): y = y0+(y1-y0)*k/n; rod((EDGE-.06,y,STOREY),(EDGE-.06,y,STOREY+1.05),.018,STEEL)
    for h, r, m in ((1.05,.024,WOOD),(.7,.012,STEEL),(.35,.012,STEEL)): rod((EDGE-.06,y0,STOREY+h),(EDGE-.06,y1,STOREY+h),r,m)
# The room upstairs.
for name in ('room, south','room, north','room, above'): block(*BLOCKS[name], WALL)
FRAME = plain('frame',(.06,.075,.09),.4,.1)
(xa,_,_), (xb,_,_) = BLOCKS['room, above']; ya, yb = BLOCKS['room, south'][1][1], BLOCKS['room, north'][0][1]
for a, b in (((ya-.06,STOREY),(ya+.012,STOREY+2.1)),((yb-.012,STOREY),(yb+.06,STOREY+2.1)),((ya-.06,STOREY+2.088),(yb+.06,STOREY+2.16))):
    block((xa-.015,*a),(xb+.015,*b), FRAME, .004)
def group(at):
    o = bpy.data.objects.new('g', None); sc.collection.objects.link(o); o.location = at; return o
def into(o, parent): o.location = o.location-parent.location; o.parent = parent; return o
door, bar = BLOCKS['door'], BLOCKS['bar']
HINGE = group((*MOTION['hinge'],0)); PANEL = plain('panel',(.05,.22,.27),.35,0,.3)
into(block(*door, PANEL, .004), HINGE)
into(block((door[0][0]-.004,door[0][1]+.2,STOREY+1.3),(door[1][0]+.004,door[1][1]-.2,STOREY+1.8), plain('pane',(.55,.75,.85),.08,0,1), .003), HINGE)
mx, my = (bar[0][0]+bar[1][0])/2, (bar[0][1]+bar[1][1])/2
into(rod((mx,my,bar[0][2]),(mx,my,bar[1][2]),.011,METAL), HINGE)
for z in (bar[0][2]+.03,bar[1][2]-.03): into(rod((door[1][0],my,z),(mx,my,z),.008,METAL), HINGE)
for name, m in (('table',WOOD),('bench',WOOD)):
    a, b = BLOCKS[name]; block((a[0],a[1],b[2]-.04),b, m, .006)
    for x in (a[0]+.05,b[0]-.05):
        for y in (a[1]+.05,b[1]-.05): block((x-.025,y-.025,a[2]),(x+.025,y+.025,b[2]-.04), FRAME, .003)
    if name == 'bench': block((a[0]+.02,a[1]+.02,b[2]),(b[0]-.02,b[1]-.02,b[2]+.0005), plain('mat',(.03,.16,.13),.7))
# The lift: a shaft of glass on a frame, a cabin with light in it, and doors on both storeys.
pane = plain('shaft glass',(.8,.93,.95),.02); t = pane.node_tree; mix = t.nodes.new('ShaderNodeMixShader'); clear = t.nodes.new('ShaderNodeBsdfTransparent')
clear.inputs[0].default_value = (.95,.985,.98,1); mix.inputs[0].default_value = .035
t.links.new(clear.outputs[0], mix.inputs[1]); t.links.new(t.nodes['Principled BSDF'].outputs[0], mix.inputs[2]); t.links.new(mix.outputs[0], t.nodes['Material Output'].inputs[0])
for name, (a, b) in BLOCKS.items():
    if not name.startswith('shaft'): continue
    if name in ('shaft, south','shaft, north','shaft, back below','shaft, front above'):
        k = 1 if 'th' in name[-2:] else 0; c = (a[k]+b[k])/2; a, b = list(a), list(b); a[k], b[k] = c-.008, c+.008; block(a, b, pane)
    else: block(a, b, STEEL, .004)
SX = BLOCKS['shaft, north'][1][0]
for x in (EDGE+.05,SX-.05):
    for y in (S0+.05,S1-.05): block((x-.05,y-.05,0),(x+.05,y+.05,5.0), STEEL, .006)
for z in (2.12,STOREY+.02,4.95):
    for y in (S0+.05,S1-.05): block((EDGE,y-.05,z-.05),(SX,y+.05,z+.05), STEEL, .006)
    if z != 2.12: block((SX-.1,S0,z-.05),(SX,S1,z+.05), STEEL, .006)
CABIN = group((0,0,0)); LIT = plain('cabin light',(1,.95,.88),.5,glow=9)
for o in (block((EDGE+.02,S0+.12,-.1),(SX-.02,S1-.12,-.002), STEEL, .004), block((EDGE+.12,S0+.12,2.1),(SX-.12,S1-.12,2.16), STEEL, .004),
          block((EDGE+.35,S0+.35,2.09),(SX-.35,S0+.45,2.099), LIT), block((EDGE+.35,S1-.45,2.09),(SX-.35,S1-.35,2.099), LIT)): o.parent = CABIN
DOORS = []   # leaves of the doors: which storey, which way they slide
d0, d1 = BLOCKS['shaft, left below'][1][1], BLOCKS['shaft, right below'][0][1]
for n, (x, z) in enumerate(((SX-.06,0),(EDGE+.05,STOREY))):
    for way, y0, y1 in ((-1,d0,(d0+d1)/2-.002),(1,(d0+d1)/2+.002,d1)):
        DOORS.append((block((x-.012,y0,z+.005),(x+.012,y1,z+2.09), METAL, .003), n, way*(y1-y0-.04)))
a, b = BLOCKS['button']; my, mz = (a[1]+b[1])/2, (a[2]+b[2])/2
block((a[0]-.001,my-.06,mz-.11),(a[0]+.006,my+.06,mz+.11), BLACK, .004)
BUTTON = rod((a[0],my,mz),(b[0],my,mz),.026,METAL,32); RING = rod((a[0],my,mz),(b[0]-.006,my,mz),.036,plain('ring',(.9,.95,1),.4,glow=.6),32)
CALLED = plain('called',(1,.36,.03),.4,glow=16)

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
# In the hall and by the walls, all of it out of the way.
rack(14.2,5.0,17.0,6.0,[.02,1.7,3.2])
for x, y, z, rows, turn, fill in ((19.6,7.4,0,2,0,.7),(18.2,7.5,0,2,.02,.5),(21.5,1.0,0,2,0,.5),(19.6,1.0,0,2,.02,.7),(6.3,11.2,STOREY,2,0,.5)):
    load(x,y,z,rows,turn,fill)
for x, y, w, d, h, turn in ((1.06,5.42,.24,.3,.22,.1),(1.04,5.75,.2,.22,.3,-.05),(1.05,6.5,.26,.34,.2,.04)): carton(x,y,BLOCKS['table'][1][2],w,d,h,turn)
for z in (STOREY+.02,STOREY+.6,STOREY+1.2):   # shelves in the room
    block((.02,7.6,z),(.5,11.6,z+.03), WOOD, .003)
    for k in range(7): carton(.26,7.95+.55*k,z+.03,.3,random.uniform(.25,.42),random.uniform(.2,.42),random.uniform(-.06,.06))
for y in (7.6,8.93,10.26,11.57): block((.02,y-.02,STOREY),(.5,y+.02,STOREY+1.7), FRAME)
for a, b in (((13,3.4),(24,3.48)),((16.4,8.3),(24,8.38))): block((*a,.001),(*b,.004), YELLOW)
# Lamps.
LAMP = plain('lamp',(1,.93,.82),.5,glow=14)
for x in (13.6,18,22):
    for y in (3.6,9.9):
        block((x-.6,y-.07,TOP-.98),(x+.6,y+.07,TOP-.9), STEEL,.005); block((x-.57,y-.05,TOP-.985),(x+.57,y+.05,TOP-.98), LAMP)
for y in (3,9): block((2.2,y-.05,STOREY-.25),(3.4,y+.05,STOREY-.21), LAMP)

# The robot: four legs, 0.66 m long, and an arm of six joints on its back, as in
# `DOG_WITH_ARM_URDF`. Where all of it is comes from `motion`.
K = 1.3
HIP, REACH, BONE, STAND = .26, .17, .245, .365   # where the legs begin, and how long and high they are
FOOT = .026
LEGS = [(sx,sy) for sx in (1,-1) for sy in (1,-1)]
def empty(parent, at=(0,0,0)):
    o = bpy.data.objects.new('joint', None); sc.collection.objects.link(o); o.parent = parent; o.location = at; return o
def turned(profile, m, squash=1.0, n=48, up=False):
    """Round a line down from its beginning: (radius, how far down)."""
    way = 1 if up else -1
    v = [(r*math.cos(2*math.pi*k/n),squash*r*math.sin(2*math.pi*k/n),way*h) for r,h in profile for k in range(n)]
    f = [(i*n+(k+1)%n,i*n+k,(i+1)*n+k,(i+1)*n+(k+1)%n) for i in range(len(profile)-1) for k in range(n)]
    f += [tuple(range(n)), tuple(reversed([(len(profile)-1)*n+k for k in range(n)]))]
    if up: f = [q[::-1] for q in f]
    o = mesh('turned', v, f, m, 0, True); o.modifiers.new('e','EDGE_SPLIT').split_angle = .7; return o
def soft(o, r=.006, n=3): e = o.modifiers.new('b','BEVEL'); e.width = r; e.segments = n; return o
def robot():
    root = empty(None)
    WHITE = plain('shell',(.80,.81,.82),.3,0,.6); DARK = plain('dark',(.018,.02,.024),.38,.2,.3); ACCENT = plain('accent',(.95,.30,.02),.35,0,.4)
    GLASS = plain('glass',(.008,.008,.01),.06,0,1); GLOW = plain('glow',(.03,.45,1),.3,glow=14); RUB = tex('Rubber004',.2,(.5,.5,.5),own=True)
    def hull(a, b, m, bevel, parent=root):
        o = block(a, b, m, bevel); o.modifiers['b'].segments = 6; o.data.polygons.foreach_set('use_smooth',[True]*len(o.data.polygons)); o.parent = parent; return o
    def across(x, y0, y1, z, r, m, parent=None):
        o = soft(rod((x,y0,z),(x,y1,z),r,m,48)); o.parent = parent; return o
    z = STAND
    hull((-.31,-.106,z-.058),(.305,.106,z+.062), DARK, .036)
    hull((-.285,-.114,z),(.275,.114,z+.085), WHITE, .034)
    for s in (-1,1): hull((-.2,s*.1145-.0014,z+.018),(.17,s*.1145+.0014,z+.026), GLOW, .001)
    # The head: a dark window with cameras, and a ring of light.
    hull((.25,-.086,z-.03),(.335,.086,z+.066), WHITE, .03)
    hull((.31,-.068,z-.012),(.341,.068,z+.05), GLASS, .014)
    for s in (-1,1): rod((.334,s*.036,z+.022),(.3435,s*.036,z+.022),.014,plain('lens',(.02,.03,.06),.05,.4,1)).parent = root
    hull((.3400,-.028,z-.002),(.3425,.028,z+.003), GLOW, .0008)
    # The lidar at the back, below the arm.
    for r, h0, h1, m in ((.046,z+.083,z+.098,DARK),(.042,z+.098,z+.142,GLASS),(.046,z+.142,z+.156,DARK),(.0425,z+.1,z+.1035,GLOW)):
        rod((-.225,0,h0),(-.225,0,h1),r,m,64).parent = root
    legs = []
    for sx, sy in LEGS:
        across(sx*HIP, sy*.1, sy*.146, z, .058, DARK, root)
        # The thigh hangs from its hip, the shank from its knee.
        long = lambda profile, q: [(r*K,h*q) for r, h in profile]
        thigh = turned(long([(.020,-.040),(.036,-.030),(.044,-.012),(.045,.01),(.038,.05),(.030,.11),(.026,.155),(.025,.185),(.018,.206)],BONE/.185), WHITE, .62)
        across(0,-.044,.044,0,.044,DARK,thigh); across(0,-.031,.031,-BONE,.027,DARK,thigh)
        shank = turned(long([(.012,-.014),(.018,-.004),(.0185,.012),(.014,.06),(.011,.12),(.0105,(BONE-FOOT)*.185/BONE)],BONE/.185), DARK, .8)
        bpy.ops.mesh.primitive_uv_sphere_add(radius=FOOT, segments=32, ring_count=16, location=(0,0,-BONE)); ball = bpy.context.object
        ball.data.materials.append(RUB); ball.data.polygons.foreach_set('use_smooth',[True]*len(ball.data.polygons)); ball.parent = shank
        legs.append((thigh, shank))
    # The arm, one joint on the other.
    def up(profile, m, parent, squash=1.0): o = turned(profile, m, squash, up=True); o.parent = parent; return o
    j1 = empty(root,(.24,0,.45)); up([(.05,-.004),(.052,.004),(.052,.03),(.044,.036),(.04,.05)], DARK, j1)
    j2 = empty(j1,(0,0,.07)); across(0,-.05,.05,0,.04,DARK,j2); across(0,-.053,.053,0,.022,ACCENT,j2)
    up([(.024,-.034),(.036,-.02),(.038,.0),(.034,.06),(.029,.2),(.028,.32),(.03,.36),(.024,.388)], WHITE, j2, .85)
    j3 = empty(j2,(0,0,.36)); across(0,-.042,.042,0,.034,DARK,j3); across(0,-.045,.045,0,.018,ACCENT,j3)
    up([(.02,-.03),(.03,-.018),(.031,.0),(.028,.06),(.025,.176)], WHITE, j3, .9)
    j4 = empty(j3,(0,0,.18)); up([(.0262,-.004),(.0262,.004),(.025,.006),(.022,.09),(.02,.13)], DARK, j4)
    j5 = empty(j4,(0,0,.15)); across(0,-.032,.032,0,.027,DARK,j5); across(0,-.034,.034,0,.013,ACCENT,j5)
    j6 = empty(j5); up([(.02,0),(.024,.012),(.024,.034)], WHITE, j6); hull((-.045,-.024,.032),(.045,.024,.079), DARK, .008, j6)
    hull((-.03,-.0246,.05),(.03,.0246,.056), GLOW, .0008, j6)
    fingers = []
    for s in (1,-1):
        f = empty(j6); fingers.append((f,s)); hull(*[tuple(sorted(q)[n] for q in ((s*.0,s*.011),(-.012,.012),(.078,.14))) for n in (0,1)], METAL, .002, f)
        hull(*[tuple(sorted(q)[n] for q in ((s*.0,s*.003),(-.0122,.0122),(.105,.1405))) for n in (0,1)], RUB, .001, f)
    return root, legs, [(j1,2),(j2,1),(j3,1),(j4,2),(j5,1),(j6,2)], fingers
ROBOT, PARTS, JOINTS, FINGERS = robot()
size = MOTION['box']; THING = block([-v/2 for v in size],[v/2 for v in size], plain('thing',(.95,.30,.02),.4,0,.3), .006)
for a, b in (((-.012,-size[1]/2-.0006,-size[2]/2-.0006),(.012,size[1]/2+.0006,size[2]/2+.0006)),): block(a, b, WRAP).parent = THING
for o in (THING, ROBOT, *(o for p in PARTS for o in p)): o.rotation_mode = 'QUATERNION'

MOMENTS, DT = MOTION['moments'], MOTION['dt']
def pose(v): return Matrix.Translation(v[:3]) @ Quaternion(v[3:]).to_matrix().to_4x4()
def hang(o, a, b, side):
    """Put a limb there: from a to b, with its axle along `side`."""
    down = (a-b).normalized(); x = side.cross(down).normalized(); y = down.cross(x)
    o.matrix_world = Matrix.Translation(a) @ Matrix((x,y,down)).transposed().to_4x4()
def place(t):
    """Everything as it is then, between two of the moments. The middle of the body."""
    k = max(0,min(len(MOMENTS)-2,int(t/DT))); q = min(1,max(0,t/DT-k)); a, b = MOMENTS[k], MOMENTS[k+1]
    mix = lambda name: [u+q*(v-u) for u, v in zip(a[name],b[name])]
    def between(name):
        r, s = Quaternion(a[name][3:]), Quaternion(b[name][3:]); return Matrix.Translation(mix(name)[:3]) @ r.slerp(s,q).to_matrix().to_4x4()
    m = between('body'); ROBOT.matrix_world = m; THING.matrix_world = between('thing'); R = m.to_3x3(); x, y, n = (R.col[i] for i in range(3)); feet = mix('feet')
    for i, ((sx,sy), (thigh, shank)) in enumerate(zip(LEGS, PARTS)):
        hip = m @ Vector((sx*HIP,sy*REACH,STAND)); foot = Vector(feet[3*i:3*i+3])+Vector((0,0,FOOT)); d = foot-hip
        long = min(d.length,1.995*BONE); d.normalize()
        back = (-x-d*(-x).dot(d)).normalized(); knee = hip+d*long/2+back*math.sqrt(BONE**2-long**2/4)
        side = back.cross(-d).normalized(); side = side if side.dot(y) > 0 else -side
        hang(thigh, hip, knee, side); hang(shank, knee, hip+d*long, side)
    for (j, axis), v in zip(JOINTS, mix('arm')): e = [0,0,0]; e[axis] = v; j.rotation_euler = e
    finger, door, below, above, cabin = mix('rest')
    for f, s in FINGERS: f.location = (s*finger,0,0)
    HINGE.rotation_euler = (0,0,door); CABIN.location = (0,0,cabin)
    for o, storey, way in DOORS: o.location.y = HOME_Y[o.name]+way*(below,above)[storey]
    pressed = t > PRESSED and t < THERE
    RING.data.materials[0] = CALLED if pressed else IDLE
    return m.translation.copy()
HOME_Y = {o.name: o.location.y for o, _, _ in DOORS}
IDLE = RING.data.materials[0]
def first(test): return DT*next(k for k, m in enumerate(MOMENTS) if test(m))
def starts(what): return first(lambda m: m['what'] == what)
# When the finger is on the button: when the arm is out furthest.
PRESSED = first(lambda m: m['what'] == 'waits for the lift')-1.0
THERE = first(lambda m: m['rest'][2] > 0)

# Daylight through the skylights.
w = bpy.data.worlds.new('w'); sc.world = w; w.use_nodes = True
b = w.node_tree.nodes['Background']; b.inputs[0].default_value = (.60,.76,1,1); b.inputs[1].default_value = 3.0
s = bpy.data.lights.new('sun','SUN'); s.energy = 26; s.angle = .009; s.color = (1,.88,.70)
so = bpy.data.objects.new('sun', s); sc.collection.objects.link(so); so.rotation_euler = (math.radians(-31),math.radians(24),0)
for y in range(0,9,3):   # light portals make it converge
    p = bpy.data.lights.new('p','AREA'); p.shape = 'RECTANGLE'; p.size = L; p.size_y = 1.1; p.cycles.is_portal = True
    o = bpy.data.objects.new('p', p); sc.collection.objects.link(o); o.location = (L/2,y+2.35,TOP-.01)

cam = bpy.data.cameras.new('c'); co = bpy.data.objects.new('c', cam); sc.collection.objects.link(co); sc.camera = co
def ease(q): q = min(1, max(0, q)); return q*q*(3-2*q)
DOOR, TAKE = starts('opens the door'), starts('takes the box')
DOWN = first(lambda m: m['what'] == 'brings it down' and m['body'][2] < STOREY-.02)
BENCH = starts('puts it down'); END = DT*(len(MOMENTS)-1)
# Seconds of film, the time of the motion from and to, and the camera: where, at what, lens.
def call(q, p): return Vector((11.75-.1*q,3.75,1.12)), Vector((10.0,2.45,.72)), 26
def ride(q, p): z = CABIN.location.z; return Vector((9.75-.2*q,5.75,1.0+.86*z)), Vector((8.7,2.0,.72+.98*z)), 33
def door_(q, p): return Vector((7.25,7.1-.1*q,STOREY+1.4)), Vector((5.2,5.98,STOREY+.68)), 25
def take(q, p): return Vector((3.0-.1*q,4.75,STOREY+1.1)), Vector((1.75,6.0,STOREY+.55)), 26
def down(q, p): return Vector((max(p.x+2.35,11.2),10.45-.1*q,max(p.z+.12,.42))), p+Vector((.1,-.03,.36)), 26
def put_(q, p): return Vector((13.75+.15*q,11.1,1.15)), Vector((14.85,9.35,.52)), 25
SHOTS = [(3.4,starts('calls the lift')+.6,THERE+1.6,call),(3.2,THERE+5.5,THERE+18.5,ride),(3.4,DOOR+.6,DOOR+8.2,door_),
         (3.0,TAKE+.3,TAKE+8.0,take),(4.6,DOWN-.5,DOWN+19,down),(2.8,BENCH+.6,END-3.5,put_)]
def frame(k):
    t = k/FPS
    for long, a, b, view in SHOTS:
        if t < long-1e-6: break
        t -= long
    q = t/long; p = place(a+q*(b-a)); eye, to, lens = view(q, p)
    co.location = eye; co.rotation_euler = (to-eye).to_track_quat('-Z','Y').to_euler(); cam.lens = lens
    cam.dof.use_dof = True; cam.dof.aperture_fstop = 4; cam.dof.focus_distance = (p+Vector((0,0,.4))-eye).length
FRAMES = round(sum(s[0] for s in SHOTS)*FPS)

sc.render.engine = 'CYCLES'; c = sc.cycles; c.device = 'CPU'; c.samples = args.samples; c.use_denoising = True; c.denoiser = 'OPENIMAGEDENOISE'
c.use_adaptive_sampling = True; c.adaptive_threshold = .03; c.max_bounces = 7; c.diffuse_bounces = 4; c.sample_clamp_indirect = 6; c.caustics_reflective = c.caustics_refractive = False
sc.render.resolution_x, sc.render.resolution_y = map(int, args.size.split('x')); sc.render.use_persistent_data = True; sc.render.threads_mode = 'AUTO'
sc.view_settings.view_transform = 'AgX'; sc.view_settings.look = 'AgX - Medium High Contrast'; sc.view_settings.exposure = .45
sc.render.image_settings.file_format = 'PNG'
os.makedirs(args.folder, exist_ok=True)
# For what is put over them: pictures, how much faster than the drive, and where in it they begin.
json.dump([[round(s[0]*FPS), (s[2]-s[1])/s[0], s[1]] for s in SHOTS], open(args.folder+'/shots.json','w'))
for k in range(FRAMES)[slice(*(int(n) if n else None for n in args.frames.split(':')))]:
    path = os.path.abspath(f'{args.folder}/{k:04d}.png')
    if os.path.exists(path): continue
    frame(k); t = time.time(); sc.render.filepath = path; bpy.ops.render.render(write_still=True)
    print(f'frame {k} of {FRAMES}: {time.time()-t:.1f} s', flush=True)
