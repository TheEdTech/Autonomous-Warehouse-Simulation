"""Reference layout for RViz, separate from the /map built by SLAM Toolbox."""
from array import array
import math
import time
import xml.etree.ElementTree as ET

try:
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid, MapMetaData
except ImportError:
    pass


def build_warehouse_occupancy_grid():
    grid = OccupancyGrid()
    grid.header.frame_id = 'odom'

    resolution = 0.10  # 10 cm per cell
    width = 420        # 42.0 m
    height = 340       # 34.0 m
    origin_x = -21.0
    origin_y = -17.0

    grid.info.resolution = resolution
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.position.x = origin_x
    grid.info.origin.position.y = origin_y
    grid.info.origin.position.z = 0.0
    grid.info.origin.orientation.w = 1.0

    # Initialize data: -1 for outside warehouse, 0 for open floor
    data = bytearray(width * height)

    def set_cell(wx, wy, val):
        c = int((wx - origin_x) / resolution)
        r = int((wy - origin_y) / resolution)
        if 0 <= c < width and 0 <= r < height:
            data[r * width + c] = val

    def fill_rect(x1, x2, y1, y2, val):
        c1 = max(0, min(width - 1, int((min(x1, x2) - origin_x) / resolution)))
        c2 = max(0, min(width - 1, int((max(x1, x2) - origin_x) / resolution)))
        r1 = max(0, min(height - 1, int((min(y1, y2) - origin_y) / resolution)))
        r2 = max(0, min(height - 1, int((max(y1, y2) - origin_y) / resolution)))
        for r in range(r1, r2 + 1):
            offset = r * width
            for c in range(c1, c2 + 1):
                data[offset + c] = val

    # 1. Fill outside building with unknown / shadow (-1 represented as 255 or 70 in standard ros map)
    # Outside perimeter |X| > 18 or |Y| > 14
    for r in range(height):
        wy = origin_y + r * resolution
        offset = r * width
        for c in range(width):
            wx = origin_x + c * resolution
            if abs(wx) > 18.2 or abs(wy) > 14.2:
                data[offset + c] = 85  # grey unexplored exterior
            else:
                data[offset + c] = 0   # white free interior

    # 2. Outer Perimeter Walls (thickness ~0.35m) -> 100 (Black obstacle)
    fill_rect(-18.2, 18.2, 13.85, 14.2, 100)   # North wall
    fill_rect(-18.2, 18.2, -14.2, -13.85, 100) # South wall
    fill_rect(-18.2, -17.85, -14.2, 14.2, 100) # West wall
    fill_rect(17.85, 18.2, -14.2, 14.2, 100)   # East wall

    # Loading dock gates along North wall (open bays with dashed markings)
    for gate_x in [-12.0, -6.0, 0.0, 6.0]:
        fill_rect(gate_x - 1.2, gate_x + 1.2, 13.8, 14.2, 50)

    # 3. Wall Racks (X = 16.2, depth 0.95m -> X in [15.72, 16.68])
    for y_center in [-9.0, -6.0, -3.0, 0.0, 3.0, 6.0, 9.0]:
        # Rack frame outline
        fill_rect(15.72, 16.68, y_center - 1.20, y_center + 1.20, 100)
        # Inner shelf area (semi-occupied)
        fill_rect(15.82, 16.58, y_center - 1.10, y_center + 1.10, 90)

    # 4. Inner Racks (X = 11.5, depth 0.95m -> X in [11.02, 11.98])
    # Restored bays at Y = -9, -6, -3, and +8. (Y between -1.8 and +6.8 is the CLEAR opening)
    for y_center in [-9.0, -6.0, -3.0, 8.0]:
        fill_rect(11.02, 11.98, y_center - 1.20, y_center + 1.20, 100)
        fill_rect(11.12, 11.88, y_center - 1.10, y_center + 1.10, 90)

    # 5. Left Wall Packing Benches & Staging
    fill_rect(-17.2, -15.8, -11.0, -7.5, 95)
    fill_rect(-17.2, -15.8, 8.5, 12.0, 95)

    # 6. Raycast obstacle shadows behind racks (simulating LiDAR shadow regions like in RViz)
    for y_center in [-9.0, -6.0, -3.0, 0.0, 3.0, 6.0, 9.0]:
        fill_rect(16.68, 17.85, y_center - 1.15, y_center + 1.15, 60)
    for y_center in [-9.0, -6.0, -3.0, 8.0]:
        fill_rect(11.98, 12.80, y_center - 1.15, y_center + 1.15, 60)

    # 7. Floor Lane Markings (Aisles at Y=2.5 and Y=0.0)
    # Staging bay yellow boxes
    for bay_x, bay_y in [(-7.0, 8.0), (-2.0, 8.0), (3.0, 8.0),
                         (-7.0, -3.0), (-2.0, -3.0), (3.0, -3.0)]:
        # Thin perimeter border for bays
        fill_rect(bay_x - 0.7, bay_x + 0.7, bay_y - 0.6, bay_y - 0.55, 30)
        fill_rect(bay_x - 0.7, bay_x + 0.7, bay_y + 0.55, bay_y + 0.6, 30)
        fill_rect(bay_x - 0.7, bay_x - 0.65, bay_y - 0.6, bay_y + 0.6, 30)
        fill_rect(bay_x + 0.65, bay_x + 0.7, bay_y - 0.6, bay_y + 0.6, 30)

    # Start bay marking at (-8.0, 2.5)
    fill_rect(-9.0, -7.0, 1.8, 1.85, 25)
    fill_rect(-9.0, -7.0, 3.15, 3.2, 25)
    fill_rect(-9.0, -8.95, 1.8, 3.2, 25)
    fill_rect(-7.05, -7.0, 1.8, 3.2, 25)

    grid.data = [int(x) if x <= 127 else int(x - 256) for x in data]
    return grid


def collision_pose(parent, element):
    x, y, z, roll, pitch, heading = map(float, element.findtext('pose', '0 0 0 0 0 0').split())
    if roll or pitch:
        raise ValueError('The warehouse navigation map expects level collision geometry.')
    px, py, pz, yaw = parent
    c, s = math.cos(yaw), math.sin(yaw)
    return px + c*x - s*y, py + s*x + c*y, pz + z, yaw + heading


def build_navigation_occupancy_grid(source, lifted_models=(), relocated_models=None):
    """Project the initial warehouse collision geometry onto the driving floor."""
    world = ET.parse(source).find('world')
    floor = world.find("model[@name='floor']/link/collision")
    size_x, size_y, _ = map(float, floor.findtext('geometry/box/size').split())
    resolution = .10
    width, height = round(size_x / resolution), round(size_y / resolution)
    origin_x, origin_y = -size_x/2, -size_y/2
    grid = OccupancyGrid()
    grid.header.frame_id = 'odom'
    grid.info.resolution = resolution
    grid.info.width, grid.info.height = width, height
    grid.info.origin.position.x, grid.info.origin.position.y = origin_x, origin_y
    grid.info.origin.orientation.w = 1.
    data = array('b', [0]) * (width * height)

    # Constrain the first drive to the warehouse floor, including at open doors.
    border = array('b', [100]) * width
    data[:width] = data[-width:] = border
    for row in range(height):
        data[row*width] = data[(row+1)*width-1] = 100

    relocated_models = relocated_models or {}
    for model in world.findall('model'):
        name = model.get('name')
        if name in ('floor', 'outside_dock_apron', 'warehouse_forklift') or name in lifted_models:
            continue
        model_pose = relocated_models.get(name) or collision_pose((0., 0., 0., 0.), model)
        for link in model.findall('link'):
            link_pose = collision_pose(model_pose, link)
            for collision in link.findall('collision'):
                x, y, z, yaw = collision_pose(link_pose, collision)
                box = collision.findtext('geometry/box/size')
                if box is not None:
                    length, width_y, height_z = map(float, box.split())
                    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
                    dx, dy = (c*length + s*width_y)/2, (s*length + c*width_y)/2
                else:
                    cylinder = collision.find('geometry/cylinder')
                    if cylinder is None:
                        raise ValueError(f'Unsupported warehouse collision: {collision.get("name")}')
                    dx = dy = float(cylinder.findtext('radius'))
                    height_z = float(cylinder.findtext('length'))
                if z + height_z/2 <= 0. or z - height_z/2 >= 2.:
                    continue
                left = max(0, math.floor((x-dx-origin_x) / resolution))
                right = min(width, math.ceil((x+dx-origin_x) / resolution))
                bottom = max(0, math.floor((y-dy-origin_y) / resolution))
                top = min(height, math.ceil((y+dy-origin_y) / resolution))
                if left < right:
                    occupied = array('b', [100]) * (right-left)
                    for row in range(bottom, top):
                        data[row*width+left:row*width+right] = occupied
    grid.data = data
    return grid


class WarehouseMapPublisher:
    def __init__(self, node, *, navigation_world=None):
        self.node = node
        self.navigation_world = navigation_world
        self.lifted_models = set()
        self.relocated_models = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        if navigation_world is None:
            topic = '/warehouse/layout_map'
            self.grid = build_warehouse_occupancy_grid()
        else:
            topic = '/warehouse/navigation_map'
            self.grid = build_navigation_occupancy_grid(navigation_world)
        self.map_pub = node.create_publisher(OccupancyGrid, topic, qos)
        self.publish()

    def remove_lifted_load(self, pallet, box):
        self.lifted_models.update((pallet, box))
        self.grid = build_navigation_occupancy_grid(self.navigation_world, self.lifted_models,
                                                    self.relocated_models)
        self.publish()

    def mark_load_placed(self, pallet, box, pallet_pose, box_pose):
        """Reinsert measured load locations after physical release and fork clearance."""
        for name, pose in ((pallet, pallet_pose), (box, box_pose)):
            x, y, z, (qx,qy,qz,qw) = pose
            heading = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
            # Trial.on_pose centers pallet feedback; SDF origin is the bottom.
            self.relocated_models[name] = (x,y,z-.07 if name.startswith('pallet') else z,heading)
            self.lifted_models.discard(name)
        self.grid = build_navigation_occupancy_grid(self.navigation_world, self.lifted_models,
                                                    self.relocated_models)
        self.publish()

    def publish(self):
        now = self.node.get_clock().now().to_msg()
        self.grid.header.stamp = now
        self.grid.info.map_load_time = now
        self.map_pub.publish(self.grid)
