"""Visual-only office showcase. Generate temporary SDFs without changing map/collisions."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

from final_layout import GOALS, SPAWN

HERE = Path(__file__).resolve().parent
CARGO_NAME = 'office_demo_parcel'
STATE_NAMESPACE = '/office_showcase'
CARGO_SIZE = (.15, .13, .12)
CARGO_X = .055
TRAY_TOP = .218
CARGO_Z = TRAY_TOP + CARGO_SIZE[2] / 2
GROUND_Z = .015 + CARGO_SIZE[2] / 2
HIDDEN_POSE = (0., 0., -5., 0.)
BASE_FRAME = 'waffle::base_link'
STATION_OFFSET = .52
PICKUP_COLOR = (.046, .51, .42, 1.)
DELIVERY_COLOR = (.14, .38, .69, 1.)
RETURN_COLOR = (.63, .36, .10, 1.)
HOME_COLOR = (.18, .27, .35, 1.)
WHITE = (.98, .98, .96, 1.)
STATIONS = {
    'printing_pickup': ('P1', PICKUP_COLOR),
    'archive_pickup': ('P2', PICKUP_COLOR),
    'admin_delivery': ('D1', DELIVERY_COLOR),
    'meeting_delivery': ('D2', DELIVERY_COLOR),
    'staff_delivery': ('D3', DELIVERY_COLOR),
    'reception_return': ('R', RETURN_COLOR),
    'home': ('H', HOME_COLOR),
}
GLYPHS = {
    'P': ('11110','10001','10001','11110','10000','10000','10000'),
    'D': ('11110','10001','10001','10001','10001','10001','11110'),
    'R': ('11110','10001','10001','11110','10100','10010','10001'),
    'H': ('10001','10001','10001','11111','10001','10001','10001'),
    '1': ('00100','01100','00100','00100','00100','00100','01110'),
    '2': ('01110','10001','00001','00110','01000','10000','11111'),
    '3': ('11110','00001','00001','01110','00001','00001','11110'),
}


def numbers(values):
    return ' '.join(f'{v:.7g}' for v in values)


def visual_box(parent, name, xyz, size, rgba, emission=None):
    visual = ET.SubElement(parent, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = numbers((*xyz, 0., 0., 0.))
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    geometry = ET.SubElement(visual, 'geometry')
    ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = numbers(size)
    material = ET.SubElement(visual, 'material')
    for field in ('ambient', 'diffuse'):
        ET.SubElement(material, field).text = numbers(rgba)
    if emission:
        ET.SubElement(material, 'emissive').text = numbers(emission)
    return visual


def parcel_ground_pose(station_pose):
    x, y, yaw = station_pose
    return (x + STATION_OFFSET*math.cos(yaw), y + STATION_OFFSET*math.sin(yaw),
            GROUND_Z, 0.)


def _station_label(link, station, x, y, label):
    """Small block lettering using visual-only horizontal runs."""
    pixel = .045
    cols = 6*len(label)-1
    for index, char in enumerate(label):
        for row, bits in enumerate(GLYPHS[char]):
            start = 0
            while start < len(bits):
                if bits[start] == '0':
                    start += 1
                    continue
                end = start+1
                while end < len(bits) and bits[end] == '1':
                    end += 1
                dx = (index*6 + (start+end-1)/2 - (cols-1)/2)*pixel
                dy = (3-row)*pixel
                visual_box(link, f'demo_label_{station}_{index}_{row}_{start}',
                           (x+dx,y+dy,.027), ((end-start)*pixel,pixel,.004),
                           WHITE, (.24,.24,.24,1.))
                start = end


def _decorate_station(link, station, label, rgba):
    visual = link.find(f"visual[@name='station_{station}_visual']")
    if visual is None:
        raise RuntimeError(f'Missing station {station} from the current world')
    x,y,*_ = map(float, visual.findtext('pose').split())
    visual.find('geometry/box/size').text = '.86 .86 .008'
    for field in ('ambient', 'diffuse'):
        visual.find(f'material/{field}').text = numbers(rgba)
    # The original floor marker remains centered at exactly the original goal.
    for k, dx,dy,sx,sy in (
        ('north',0,.40,.79,.035),('south',0,-.40,.79,.035),
        ('east',.40,0,.035,.79),('west',-.40,0,.035,.79)):
        visual_box(link,f'demo_border_{station}_{k}',(x+dx,y+dy,.023),
                   (sx,sy,.004),WHITE)
    _station_label(link,station,x,y,label)


def _insert_parcel(world):
    """Pure visualization proxy: no collision geometries, no mass added to Waffle."""
    model = ET.SubElement(world, 'model', name=CARGO_NAME)
    ET.SubElement(model, 'pose').text = numbers((*HIDDEN_POSE[:3],0.,0.,HIDDEN_POSE[3]))
    ET.SubElement(model, 'static').text = 'false'
    link = ET.SubElement(model, 'link', name='parcel_link')
    ET.SubElement(link,'gravity').text='false'
    ET.SubElement(link,'kinematic').text='true'
    inertial=ET.SubElement(link,'inertial')
    ET.SubElement(inertial,'mass').text='.05'
    inertia=ET.SubElement(inertial,'inertia')
    for k in ('ixx','iyy','izz'):
        ET.SubElement(inertia,k).text='.0001'
    for k in ('ixy','ixz','iyz'):
        ET.SubElement(inertia,k).text='0'
    sx,sy,sz=CARGO_SIZE
    visual_box(link,'carton',(0,0,0),CARGO_SIZE,(.93,.55,.17,1.),(.06,.024,0.,1.))
    visual_box(link,'tape_top',(0,0,sz/2+.001),(sx+.002,.032,.002),(.97,.86,.60,1.))
    for side in (-1,1):
        visual_box(link,f'tape_side_{side}',(side*(sx/2+.001),0,0),
                   (.002,.032,sz),(.97,.86,.60,1.))
    visual_box(link,'shipping_label',(.036,.04,sz/2+.002),(.055,.043,.002),WHITE)
    visual_box(link,'label_line',(.036,.04,sz/2+.003),(.037,.006,.001),(.20,.24,.27,1.))


def make_showcase_world(source, destination, cargo=True):
    tree=ET.parse(source)
    world=tree.find('world')
    link=world.find("model[@name='office_structure']/link")
    for station,(label,rgba) in STATIONS.items():
        _decorate_station(link,station,label,rgba)
    if cargo:
        if any(p.get('filename','').endswith('libgazebo_ros_state.so') for p in world.findall('plugin')):
            raise RuntimeError('World already has gazebo_ros_state; use original office_final world')
        plugin=ET.SubElement(world,'plugin',name='office_showcase_state',filename='libgazebo_ros_state.so')
        ros=ET.SubElement(plugin,'ros')
        ET.SubElement(ros,'namespace').text=STATE_NAMESPACE
        ET.SubElement(plugin,'update_rate').text='10.0'
        _insert_parcel(world)
    ET.indent(tree,space='  ')
    tree.write(destination,encoding='utf-8',xml_declaration=True)


def add_visual_tray(robot_sdf):
    """Attach visual-only structure directly to base_link on the guarded SDF copy."""
    tree=ET.parse(robot_sdf)
    base=tree.find(".//link[@name='base_link']")
    if base is None:
        raise RuntimeError('Waffle base_link not found')
    visual_box(base,'demo_cargo_tray',(CARGO_X,0.,TRAY_TOP-.008),
               (.185,.16,.016),(.19,.25,.29,1.))
    for side in (-1,1):
        visual_box(base,f'demo_cargo_support_{side}',(CARGO_X,side*.059,.14),
                   (.025,.025,.14),(.24,.30,.34,1.))
    tree.write(robot_sdf,encoding='utf-8',xml_declaration=False)
