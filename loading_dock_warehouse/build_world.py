"""Build the warehouse from local primitives and the verified forklift assets.
Run with Python 3; no CAD, Fuel downloads, or third-party Python modules needed.
"""
from pathlib import Path
import copy, json, math, random
import xml.etree.ElementTree as E
from warehouse_route import pickup_bay_numbers
from warehouse_sensors import add_forklift_sensors

ROOT=Path(__file__).resolve().parent
WORLD='loading_dock_warehouse'
PICKUP_X=3.0
PICKUP_Y=8.0
PICKUP_POSITIONS=[(3.0,8.0),(-7.0,8.0),(-2.0,8.0),(-7.0,-3.0),(-2.0,-3.0),(3.0,-3.0)]
random.seed(18)
C={'concrete':(.47,.49,.50,1),'wall':(.77,.79,.79,1),'steel':(.29,.33,.36,1),
   'silver':(.62,.65,.66,1),'dark':(.075,.09,.11,1),'blue':(.07,.24,.43,1),
   'orange':(.96,.40,.055,1),'yellow':(.98,.76,.07,1),'wood':(.55,.36,.18,1),
   'carton':(.64,.46,.28,1),'tape':(.78,.66,.46,1),'white':(.92,.94,.93,1),
   'green':(.12,.40,.24,1),'red':(.70,.08,.06,1),'screen':(.04,.18,.24,1),
   'shelf_green':(.15,.55,.30,1),'rack_blue':(.08,.30,.65,1)}
def add(p,tag,text=None,**attrs):
    n=E.SubElement(p,tag,attrs)
    if text is not None:n.text=str(text)
    return n
def vec(values):return ' '.join(f'{v:.7g}' for v in values)
root=E.Element('sdf',version='1.9');world=add(root,'world',name=WORLD)
physics=add(world,'physics',name='default',type='ignored');add(physics,'max_step_size',.001);add(physics,'real_time_factor',1)
add(world,'gravity','0 0 -9.81')
for filename,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:
    add(world,'plugin',filename='gz-sim-'+filename+'-system',name='gz::sim::systems::'+name)
scene=add(world,'scene');add(scene,'ambient','.55 .57 .59 1');add(scene,'background','.72 .79 .85 1');add(scene,'shadows','true')
sun=add(world,'light',name='sun',type='directional');add(sun,'pose','-10 -10 12 0 0 0');add(sun,'direction','.4 .5 -1');add(sun,'diffuse','.80 .79 .74 1');add(sun,'specular','.12 .12 .12 1');add(sun,'cast_shadows','true')

inventory=[]
def model(name,origin=(0,0,0),static=True,category='decor'):
    m=add(world,'model',name=name);add(m,'static',str(static).lower());add(m,'pose',vec((*origin,0,0,0)))
    inventory.append({'name':name,'category':category,'position':origin})
    return add(m,'link',name='body')
def shape(link,kind,xyz,size,color='steel',collision=True,rpy=(0,0,0),emissive=False):
    name=f'part_{len(link.findall("visual")):04d}'
    for tag in (['visual','collision'] if collision else ['visual']):
        item=add(link,tag,name=name+('_collision' if tag=='collision' else ''))
        add(item,'pose',vec((*xyz,*rpy)));g=add(item,'geometry');body=add(g,kind)
        if kind=='box':add(body,'size',vec(size))
        elif kind=='cylinder':add(body,'radius',size[0]);add(body,'length',size[1])
        if tag=='visual':
            mat=add(item,'material');add(mat,'ambient',vec(C[color]));add(mat,'diffuse',vec(C[color]))
            if emissive:add(mat,'emissive',vec(tuple(v*.65 for v in C[color][:3])+(1,)))
            add(item,'cast_shadows','true' if collision else 'false')
def box(link,xyz,size,color='steel',collision=True,rpy=(0,0,0),emissive=False):shape(link,'box',xyz,size,color,collision,rpy,emissive)
def cyl(link,xyz,radius,length,color='steel',collision=True,rpy=(0,0,0)):shape(link,'cylinder',xyz,(radius,length),color,collision,rpy)
def line(link,a,b,width=.045,color='yellow'):
    dx,dy=b[0]-a[0],b[1]-a[1];L=math.hypot(dx,dy)
    box(link,((a[0]+b[0])/2,(a[1]+b[1])/2,.002),(L,width,.003),color,False,(0,0,math.atan2(dy,dx)))
def rect(link,x,y,sx,sy):
    for a,b in [((x-sx/2,y-sy/2),(x+sx/2,y-sy/2)),((x+sx/2,y-sy/2),(x+sx/2,y+sy/2)),((x+sx/2,y+sy/2),(x-sx/2,y+sy/2)),((x-sx/2,y+sy/2),(x-sx/2,y-sy/2))]:line(link,a,b)

def draw_pickup_labels(link, stations):
    """Bake all bay lettering into one flat visual mesh."""
    glyphs = {
        'B': ('110', '101', '110', '101', '110'),
        'A': ('010', '101', '111', '101', '101'),
        'Y': ('101', '101', '010', '010', '010'),
        '1': ('010', '110', '010', '010', '111'),
        '2': ('110', '001', '010', '100', '111'),
        '3': ('110', '001', '010', '001', '110'),
        '4': ('101', '101', '111', '001', '001'),
        '5': ('111', '100', '110', '001', '110'),
        '6': ('011', '100', '111', '101', '111'),
    }
    numbers = pickup_bay_numbers(stations)
    obj = ['# Warehouse pickup bay floor lettering', 'vn 0 0 1', 'o pickup_bays']
    vertex = 1
    pixel = .063
    for station in sorted(stations, key=lambda station: numbers[station['id']]):
        x, y = station['position_xy_m']
        label = f'BAY {numbers[station["id"]]}'
        x -= .89
        box(link, (x, y, .004), (.42, 1.32, .004), 'white', False)
        link.findall('visual')[-1].set('name', f'pickup_bay_{numbers[station["id"]]}_plate')
        obj.append(f'# {label}')
        for col, glyph in enumerate(label):
            if glyph == ' ':
                continue
            for row, cells in enumerate(glyphs[glyph]):
                for offset, cell in enumerate(cells):
                    if cell == '0':
                        continue
                    a = x + (1.5 - row) * pixel
                    b = y + (9.5 - 4 * col - offset) * pixel
                    obj.extend(f'v {u:.5f} {v:.5f} .008' for u, v in
                               ((a, b-pixel), (a+pixel, b-pixel), (a+pixel, b), (a, b)))
                    obj.append(f'f {vertex}//1 {vertex+1}//1 {vertex+2}//1 {vertex+3}//1')
                    vertex += 4
    (ROOT / 'pickup_bay_labels.obj').write_text('\n'.join(obj) + '\n', encoding='ascii')
    visual = add(link, 'visual', name='pickup_bay_lettering')
    add(add(add(visual, 'geometry'), 'mesh'), 'uri', 'pickup_bay_labels.obj')
    material = add(visual, 'material')
    add(material, 'ambient', vec(C['dark']))
    add(material, 'diffuse', vec(C['dark']))
    add(visual, 'cast_shadows', 'false')

def pallet(link,x,y,bottom=0.,scale=1.):
    # Decorative pallets are static. Only the named 'pallet' model is dynamic.
    sx,sy=.8*scale,.6*scale
    for z in [.0125,.1275]:box(link,(x,y,bottom+z*scale),(sx,sy,.025*scale),'wood',False)
    for yy in [-.255,0,.255]:box(link,(x,y+yy*scale,bottom+.07*scale),(sx,.09*scale,.09*scale),'wood',False)
def carton(link,x,y,z,s=(.4,.4,.4),collision=True):
    box(link,(x,y,z),s,'carton',collision)
    box(link,(x,y,z+s[2]/2+.001),(.055,s[1]+.002,.002),'tape',False)
    box(link,(x,y-s[1]/2-.001,z),(.12,.002,.075),'white',False)
def bollard(link,x,y):
    cyl(link,(x,y,.045),.17,.09,'dark');cyl(link,(x,y,.52),.075,1.0,'yellow');cyl(link,(x,y,.72),.077,.10,'dark',False)

# Building: open front and open roof panels for camera access; roof services remain.
floor=model('floor',category='building');box(floor,(0,0,-.10),(36,28,.20),'concrete')
apron=model('outside_dock_apron',category='building');box(apron,(0,18,-.10),(36,8,.20),'concrete')
walls=model('warehouse_walls',category='building')
for x in [-18,18]:box(walls,(x,0,4),(.20,28,8),'wall')
box(walls,(0,-14,7.7),(36,.20,.60),'wall')
docks=[-10,-3,4,11];left=-18.
for x in docks:
    edge=x-2.2
    if edge>left:box(walls,((left+edge)/2,14,4),(edge-left,.2,8),'wall')
    left=x+2.2
box(walls,((left+18)/2,14,4),(18-left,.2,8),'wall')
box(walls,(0,14,6.8),(36,.2,2.4),'wall')
# Thin visual floor joints; no raised collision strips.
joints=model('concrete_expansion_joints',category='floor_marking')
for x in range(-16,18,4):line(joints,(x,-13.8),(x,13.8),.013,'steel')
for y in range(-12,14,4):line(joints,(-17.8,y),(17.8,y),.013,'steel')
columns=model('steel_columns',category='building')
for x in [-17.45,17.45]:
    for y in [-10,-2,6,13]:
        box(columns,(x,y,4),(.25,.25,8),'steel');box(columns,(x,y,.35),(.40,.40,.70),'yellow')
roof=model('roof_beams_and_services',category='ceiling')
for y in [-10,-3,4,11]:box(roof,(0,y,8.1),(35.5,.16,.28),'steel',False)
for x in [-15,-9,-3,3,9,15]:box(roof,(x,0,8.32),(.12,27,.16),'silver',False)
for x in [-6,6]:
    cyl(roof,(x,0,7.55),.25,24,'silver',False,(math.pi/2,0,0))
    for y in [-9,-3,3,9]:
        box(roof,(x,y,7.15),(1.1,.35,.08),'white',False,emissive=True)
for x in [-16.8,16.8]:box(roof,(x,0,7.0),(.10,27,.12),'red',False)
for i,(x,y) in enumerate([(-8,-5),(8,-5),(-8,7),(8,7)]):
    l=add(world,'light',name=f'ceiling_light_{i}',type='point');add(l,'pose',vec((x,y,6.7,0,0,0)));add(l,'diffuse','.45 .45 .43 1');add(l,'specular','.02 .02 .02 1');add(l,'cast_shadows','false')
    at=add(l,'attenuation');add(at,'range',18);add(at,'constant',1);add(at,'linear',.03);add(at,'quadratic',.01)

segments={'0':'abcdef','1':'bc','2':'abged','3':'abgcd','4':'fgbc'}
def digit(link,x,y,z,n):
    for seg in segments[n]:
        dx,dz,vertical={'a':(0,.30,False),'b':(.17,.15,True),'c':(.17,-.15,True),'d':(0,-.30,False),'e':(-.17,-.15,True),'f':(-.17,.15,True),'g':(0,0,False)}[seg]
        box(link,(x+dx,y,z+dz),(.045,.025,.26) if vertical else (.30,.025,.045),'blue',False)
for i,x in enumerate(docks):
    dock=model(f'loading_dock_{i+1:02d}',category='dock')
    for xx in [x-2.28,x+2.28]:box(dock,(xx,13.8,2.8),(.12,.20,5.6),'steel');bollard(dock,xx,12.9)
    box(dock,(x,13.8,5.65),(4.7,.30,.25),'steel')
    if i:
        box(dock,(x,13.92,2.78),(4.35,.12,5.5),'silver')
        for z in [j*.28+.15 for j in range(20)]:box(dock,(x,13.83,z),(4.34,.035,.025),'steel',False)
        for xx in [x-1.25,x+1.25]:box(dock,(xx,13.81,2.15),(.65,.035,.23),'screen',False)
    else:box(dock,(x,13.83,5.4),(4.3,.25,.40),'silver')
    box(dock,(x,13.78,6.25),(1.5,.08,.92),'white',False)
    digit(dock,x-.28,13.72,6.25,'0');digit(dock,x+.28,13.72,6.25,str(i+1))
    box(dock,(x,12.95,.015),(3.8,1.5,.03),'dark')
    # Cable reel, door panel and wheel guide.
    cyl(dock,(x+2.75,13.5,2.5),.22,.12,'yellow',False,(math.pi/2,0,0))
    box(dock,(x+2.75,13.48,1.25),(.20,.13,.36),'dark')
    for z,c in [(1.34,'green'),(1.18,'red')]:cyl(dock,(x+2.75,13.4,z),.035,.025,c,False,(math.pi/2,0,0))

truck=model('parked_trailer_outside_open_dock',category='exterior')
box(truck,(-10,18.6,2.25),(2.9,6.6,3.1),'white');box(truck,(-10,18.6,.72),(3.0,6.8,.20),'dark')
for x in [-11.25,-8.75]:
    for y in [19.2,20.5]:cyl(truck,(x,y,.45),.43,.23,'dark',False,(0,math.pi/2,0))

RACK_LENGTH=2.40
RACK_DEPTH=.95
RACK_LEVELS=[.50,1.20,1.90,2.60]
bay_inventory=[]
def rack(name,x,y,occupancy):
    # Uniform green prototype style, preserving the long orange bays' length.
    # Rear racks have mixed occupancy and several completely empty lower bays.
    l=model(name,(x,y,0),category='rack');height=3.10
    for xx in [-.45,.45]:
        for yy in [-1.15,1.15]:box(l,(xx,yy,height/2),(.06,.06,height),'rack_blue')
    for level,occupied in zip(RACK_LEVELS,occupancy):
        box(l,(0,0,level-.025),(RACK_DEPTH,RACK_LENGTH,.05),'shelf_green')
        slots=[-.78,0,.78]
        for slot in occupied:carton(l,0,slots[slot],level+.25,(.65,.62,.5),True)
        bay_inventory.append({'rack':name,'surface_height_m':level,'reachable':level<=1.20,
                              'occupied_slots':occupied,'empty_slots':[i for i in range(3) if i not in occupied],
                              'slot_centres_xy_m':[[x,y+yy] for yy in slots]})
    return l
stock_plan=[
    [[],[0],[0,2],[1]],
    [[2],[],[0,1,2],[0,2]],
    [[],[],[1],[0,1,2]],
    [[0],[],[0,2],[1,2]],
    [[],[2],[1],[0,2]],
    [[1],[],[0,1,2],[0]],
    [[],[],[0,2],[0,1]],
]
for y,occupancy in zip([-9,-6,-3,0,3,6,9],stock_plan):rack('wall_rack_'+str(y).replace('-','m'),16.2,y,occupancy)
# Restore the original front bays. Only the middle bay at Y=2.5 is omitted,
# leaving an 8.6 m opening between the Y=-3 and Y=8 racks for rear access.
for y,plan_index in [(-9,0),(-6,2),(-3,4),(8,6)]:
    rack('inner_rack_'+str(y).replace('-','m'),11.5,y,stock_plan[plan_index])

# Three matching movable pickup loads on each side of the central lane.
assets=E.parse(ROOT/'robot_assets.sdf').getroot()
placements={'warehouse_forklift':(-8,2.5,0)}
pickup_stations=[]
for index,(x,y) in enumerate(PICKUP_POSITIONS):
    suffix='' if index==0 else f'_{index+1:02d}'
    pallet_name='pallet'+suffix;box_name='test_box'+suffix
    placements[pallet_name]=(x,y,.002);placements[box_name]=(x,y,.343)
    pickup_stations.append({'id':index+1,'pallet_model':pallet_name,'box_model':box_name,'position_xy_m':[x,y],
                            'side':'loading_dock_side' if y==8 else 'opposite_side','fork_entry_axis':'X'})
for name,xyz in placements.items():
    template='pallet' if name.startswith('pallet') else 'test_box' if name.startswith('test_box') else name
    m=copy.deepcopy(assets.find(f"model[@name='{template}']"));m.set('name',name);p=m.find('pose')
    if p is None:p=add(m,'pose')
    p.text=vec((*xyz,0,0,0));world.append(m);inventory.append({'name':name,'category':'active_robot' if name=='warehouse_forklift' else 'active_task','position':xyz})

packing=model('left_wall_packing_benches',category='packing')
for y in [-9,-5,-1,3]:
    box(packing,(-16.3,y,.93),(1.5,2.8,.08),'silver')
    for x in [-16.9,-15.7]:
        for yy in [y-1.25,y+1.25]:box(packing,(x,yy,.44),(.06,.06,.88),'steel')
    box(packing,(-16.3,y,.24),(1.35,2.65,.05),'steel')
    box(packing,(-16.4,y+.55,1.25),(.08,.60,.43),'screen',False)
    box(packing,(-16.36,y+.55,1.04),(.10,.07,.3),'dark',False)
    box(packing,(-16.1,y+.55,1.0),(.30,.55,.035),'dark',False)
    carton(packing,-16.25,y-.65,1.18,(.42,.5,.42),False)
    for yy in [y-.7,y+.4]:box(packing,(-16.2,yy,.44),(.65,.70,.35),'blue',False)
    cyl(packing,(-15.95,y-.1,1.13),.07,.32,'white',False)
    for yy in [y-.45,y-.2]:box(packing,(-16.95,yy,1.0),(.18,.17,.035),'yellow',False)
wrap=model('stretch_wrap_station',(-14,8,0),category='packing')
cyl(wrap,(0,0,.06),1.0,.12,'yellow');box(wrap,(.85,.4,1.65),(.25,.35,3.1),'blue')
cyl(wrap,(.65,.2,1.1),.18,.8,'white',False);pallet(wrap,0,0,.12,1.3);carton(wrap,0,0,.70,(.7,.65,.8))

staging=model('central_static_staging_loads',category='staging')
for x in [-7,-2,3]:
    for y in [8,10.5]:
        if (x,y) in PICKUP_POSITIONS:continue # every front-row load is a real pickup
        pallet(staging,x,y,0.,1.5);box(staging,(x,y,.10),(1.2,.9,.2),'wood')
        carton(staging,x,y,.69,(1.05,.78,.96))
        box(staging,(x,y,.76),(1.06,.79,.025),'tape',False)
mark=model('floor_lane_markings',category='floor_marking')
for x in [-14.7,9.8]:line(mark,(x,-12),(x,11.8),.07)
for y in [.4,4.6]:line(mark,(-14.7,y),(10,y),.07)
for x in [-7,-2,3]:
    for y in [8,10.5,-3]:rect(mark,x,y,2.6,2.1)
rect(mark,-8,2.5,2.8,1.6)
for x in [-11,-7,-3,1,5]:
    line(mark,(x,-10),(x+1,-10),.12);line(mark,(x+1,-10),(x+.65,-9.75),.12);line(mark,(x+1,-10),(x+.65,-10.25),.12)
for y in [5.4,5.75,6.1,6.45]:box(mark,(-13,y,.004),(3.3,.18,.004),'white',False)

stack=model('empty_pallet_stacks',category='decor')
for x,y,count in [(-16.2,11,7),(-11.8,10.2,5),(6.9,11.5,6),(-15.5,-11.8,4)]:
    for i in range(count):pallet(stack,x,y,i*.168,1.2)
    box(stack,(x,y,count*.084),(.96,.72,count*.168),'wood',True)
bins=model('recycling_bins',category='decor')
for x,color in zip([-11.7,-10.8,-9.9],['green','blue','red']):
    box(bins,(x,11.55,.55),(.62,.62,.96),color);box(bins,(x,11.55,1.06),(.69,.70,.08),'dark',False)
    for xx in [x-.23,x+.23]:cyl(bins,(xx,11.72,.12),.11,.06,'dark',False,(0,math.pi/2,0))
charger=model('charging_and_maintenance_corner',(7.3,-10.5,0),category='charging')
for x in [-.7,.7]:
    box(charger,(x,0,.92),(.45,.40,1.4),'dark');box(charger,(x,-.22,1.2),(.22,.03,.22),'green',False,emissive=True)
    box(charger,(x,-.3,.48),(.05,.05,.65),'dark',False)
rect(mark,7.3,-9.5,3.7,3.0)
draw_pickup_labels(mark, pickup_stations)
tool=model('maintenance_trolley',(-12.3,-7.2,0),category='decor')
box(tool,(0,0,.48),(.9,.6,.7),'dark');box(tool,(0,0,.86),(1.0,.67,.07),'silver')
for z in [.3,.48,.66]:box(tool,(0,-.315,z),(.65,.02,.025),'silver',False)
for x in [-.36,.36]:
    for y in [-.23,.23]:cyl(tool,(x,y,.10),.09,.05,'dark',False,(math.pi/2,0,0))
jack=model('parked_pallet_jack',(-12.4,-9.4,0),category='decor')
for y in [-.22,.22]:box(jack,(.4,y,.09),(1.2,.12,.12),'yellow')
box(jack,(-.3,0,.25),(.30,.57,.30),'yellow');cyl(jack,(-.40,0,.73),.025,.9,'dark')
box(jack,(-.4,0,1.17),(.08,.46,.06),'dark',False)
for y in [-.2,.2]:cyl(jack,(-.3,y,.13),.12,.07,'dark',False,(math.pi/2,0,0))

walls_detail=model('wall_clock_notices_and_fire_equipment',category='decor')
cyl(walls_detail,(-17.82,-5,4.0),.43,.06,'dark',False,(0,math.pi/2,0))
cyl(walls_detail,(-17.77,-5,4.0),.39,.02,'white',False,(0,math.pi/2,0))
box(walls_detail,(-17.74,-4.9,4.0),(.02,.22,.025),'dark',False);box(walls_detail,(-17.74,-5,4.13),(.02,.025,.26),'dark',False)
for y in [-9,0,8]:
    box(walls_detail,(-17.78,y,2.1),(.07,1.0,.75),'wood',False)
    for yy in [y-.27,y,y+.27]:box(walls_detail,(-17.72,yy,2.12),(.02,.21,.45),'white',False)
for x,y in [(-17.6,-11),(17.6,-10),(-17.6,7)]:
    cyl(walls_detail,(x,y,1.2),.12,.50,'red',False);box(walls_detail,(x,y,1.52),(.15,.15,.08),'dark',False)
for y in [-8,2,10]:
    box(walls_detail,(-17.65,y,4.6),(.15,.08,1.0),'steel',False)
    for a in [0,math.pi/2]:box(walls_detail,(-17.5,y,4.65),(.045,.65,.09),'dark',False,(a,0,0))
for y in [-11,-3,5]:box(walls_detail,(-17.8,y,6.0),(.07,2.8,.08),'steel',False)
box(walls_detail,(-17.82,11.6,1.15),(.08,1.0,2.3),'blue',False)
box(walls_detail,(-17.75,11.6,1.65),(.025,.50,.45),'screen',False)
box(walls_detail,(-17.70,11.28,1.0),(.06,.20,.04),'silver',False)
for yy in [-11.8,-11.3,-10.8]:
    box(walls_detail,(-17.70,yy,1.9),(.045,.30,.50),'yellow',False)
    box(walls_detail,(-17.67,yy,1.85),(.05,.32,.045),'silver',False)
cones=model('stored_traffic_cones',(-15.7,6.1,0),category='decor')
for x in [-.35,.35]:
    box(cones,(x,0,.035),(.34,.34,.07),'dark')
    for z,r,c in [(.16,.13,'orange'),(.32,.10,'white'),(.47,.06,'orange')]:cyl(cones,(x,0,z),r,.16,c,False)

# Initial camera is inside the front cutaway, directed toward the dock wall.
gui=add(world,'gui',fullscreen='false')
p=add(gui,'plugin',filename='MinimalScene',name='3D View');g=add(p,'gz-gui');add(g,'title','3D View');add(g,'property','false',type='bool',key='showTitleBar');add(g,'property','docked',type='string',key='state')
add(p,'engine','ogre2');add(p,'scene','scene');add(p,'ambient_light','.55 .57 .59');add(p,'background_color','.72 .79 .85');add(p,'camera_pose','-11 -12.5 6.8 0 .22 .82')
clip=add(p,'camera_clip');add(clip,'near',.05);add(clip,'far',150)
for filename, name in [
    ('GzSceneManager', 'Scene Manager'),
    ('InteractiveViewControl', 'View control'),
    ('CameraTracking', 'Camera tracking'),
    ('EntityContextMenuPlugin', 'Entity menu'),
    ('EntityTree', 'Entity tree'),
    ('ComponentInspector', 'Component inspector'),
]:
    add(gui, 'plugin', filename=filename, name=name)


def floating_tool(filename, title, width, height, target=None, *, left='left', top='top'):
    plugin = add(gui, 'plugin', filename=filename, name=title)
    config = add(plugin, 'gz-gui')
    add(config, 'title', title)
    for key, typ, value in [
        ('showTitleBar', 'bool', 'false'),
        ('resizable', 'bool', 'false'),
        ('width', 'double', width),
        ('height', 'double', height),
        ('state', 'string', 'floating'),
    ]:
        add(config, 'property', value, key=key, type=typ)
    if target:
        anchors = add(config, 'anchors', target=target)
        add(anchors, 'line', own='left', target=left)
        add(anchors, 'line', own='top', target=top)


# Spawn handles placement events from the primitive buttons and copy/paste.
floating_tool('SelectEntities', 'Select entities', 0, 0)
floating_tool('Spawn', 'Spawn', 0, 0)
floating_tool('Shapes', 'Shapes', 306, 50, '3D View')
floating_tool('Lights', 'Lights', 153, 50, 'Shapes', left='right')
floating_tool('TransformControl', 'Transform control', 255, 50, 'Shapes', top='bottom')
floating_tool('Screenshot', 'Screenshot', 51, 50, 'Transform control', left='right')
floating_tool('CopyPaste', 'Copy/Paste', 102, 50, 'Screenshot', left='right')

p=add(gui,'plugin',filename='WorldControl',name='World control');g=add(p,'gz-gui')
for key,typ,value in [('showTitleBar','bool','false'),('resizable','bool','false'),('height','double','72'),('width','double','121'),('state','string','floating')]:add(g,'property',value,key=key,type=typ)
anchors=add(g,'anchors',target='3D View');add(anchors,'line',own='left',target='left');add(anchors,'line',own='bottom',target='bottom')
add(p,'play_pause','true');add(p,'step','true');add(p,'start_paused','false');add(p,'service','/world/'+WORLD+'/control');add(p,'stats_topic','/world/'+WORLD+'/stats')
p=add(gui,'plugin',filename='WorldStats',name='World stats');add(p,'sim_time','true');add(p,'real_time_factor','true');add(p,'topic','/world/'+WORLD+'/stats')

add_forklift_sensors(world)
E.indent(root,space='  ');E.ElementTree(root).write(ROOT/'warehouse_world.sdf',encoding='utf-8',xml_declaration=True)
manifest={'world':WORLD,'interior_size_m':[36,28,8],'reference':'Loading dock warehouse with packing left, racks right, staging centrally',
          'rack_style':'uniform_green_shelves_blue_posts','rack_length_m':RACK_LENGTH,'rack_depth_m':RACK_DEPTH,'rack_levels_m':RACK_LEVELS,
          'rack_bays':bay_inventory,'clear_rear_access_corridor_xy_m':[12.1,15.6,-11,11],
          'middle_access_passage_xy_m':[9.8,15.6,-1.7,6.7],
          'pickup_station':{'name':'right_loading_dock_pickup','position_xy_m':[PICKUP_X,PICKUP_Y],'fork_entry_axis':'X'},
          'pickup_stations':pickup_stations,'movable_load_count':len(pickup_stations),
          'active_shelf_levels_m':[.5,1.2],'active_models':placements,
          'manual_only':False,'automatic_trial':{'script':'auto_pick_and_place.py','default_pickup':6,
          'default_row':'back','default_level':2,'navigation':'known_layout_waypoints'},'items':inventory}
(ROOT/'world_layout.json').write_text(json.dumps(manifest,indent=2))
print(f'Built {len(world.findall("model"))} models; {len(world.findall(".//visual"))} visuals; {len(world.findall(".//collision"))} collisions.')
