"""Gazebo sensor definitions and ROS topics shared by the world and launcher."""
import xml.etree.ElementTree as ET

LIDAR_FRAME = 'forklift_lidar'
LIDAR_TOPIC = '/scan'
LIDAR_POSITION = (-.53, 0., .76)
CAMERA_FRAME = 'forklift_camera'
CAMERA_OPTICAL_FRAME = 'forklift_camera_optical'
CAMERA_TOPIC = '/forklift/camera'
CAMERA_POSITION = (.10, 0., .22)  # Relative to the moving fork carriage.
CAMERA_PITCH = .24
DRIVING_CAMERA_FRAME = 'forklift_driving_camera'
DRIVING_CAMERA_OPTICAL_FRAME = 'forklift_driving_camera_optical'
DRIVING_CAMERA_TOPIC = '/forklift/driving_camera'
DRIVING_IMAGE_TOPIC = f'{DRIVING_CAMERA_TOPIC}/image'
DRIVING_CAMERA_POSITION = (.64, -.43, 1.48)  # Fixed to the chassis, outside the mast rail.
DRIVING_CAMERA_PITCH = .16
CAMERA_POST_VISIBILITY = 0x100
FORK_REST_POSITION = (.72, 0., .0575)

SENSOR_BRIDGES = (
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    f'{CAMERA_TOPIC}/image@sensor_msgs/msg/Image[gz.msgs.Image',
    f'{CAMERA_TOPIC}/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
    f'{CAMERA_TOPIC}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
    f'{DRIVING_IMAGE_TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image',
    f'{DRIVING_CAMERA_TOPIC}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
)


def _attach(link, name, kind, topic, position, pitch, frequency, parameters):
    sensor = ET.SubElement(link, 'sensor', name=name, type=kind)
    ET.SubElement(sensor, 'pose').text = ' '.join(map(str, (*position, 0., pitch, 0.)))
    ET.SubElement(sensor, 'topic').text = topic
    ET.SubElement(sensor, 'gz_frame_id').text = name
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = str(frequency)
    sensor.append(ET.fromstring(parameters))
    return sensor


def _housing(link, name, xyz, dimensions, shape, color):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = ' '.join(map(str, (*xyz, 0., 0., 0.)))
    geometry = ET.SubElement(ET.SubElement(visual, 'geometry'), shape)
    for key, value in dimensions.items():
        ET.SubElement(geometry, key).text = value
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = color
    ET.SubElement(material, 'diffuse').text = color
    return visual


def add_driving_camera(base):
    """Attach the RGB camera and its visual mount to a current or older warehouse."""
    existing = base.find(f"sensor[@name='{DRIVING_CAMERA_FRAME}']")
    if existing is not None:
        return existing

    _housing(base, 'driving_camera_plate', (.48, -.30, .475), {'size': '.12 .085 .03'},
             'box', '.12 .14 .16 1')
    post = _housing(base, 'driving_camera_post', (.48, -.30, .96),
                    {'radius': '.018', 'length': '.95'}, 'cylinder', '.12 .14 .16 1')
    # The post crosses the scan plane. Exclude it from LiDAR while keeping it visible.
    ET.SubElement(post, 'visibility_flags').text = str(CAMERA_POST_VISIBILITY)
    lidar = base.find("sensor[@type='gpu_lidar']/lidar")
    mask = lidar.find('visibility_mask')
    if mask is None:
        mask = ET.SubElement(lidar, 'visibility_mask')
    mask.text = str(int(mask.text or '4294967295') & ~CAMERA_POST_VISIBILITY)
    _housing(base, 'driving_camera_bracket', (.545, -.365, 1.435), {'size': '.17 .16 .025'},
             'box', '.12 .14 .16 1')
    _housing(base, 'driving_camera_housing', (.59, -.43, 1.48), {'size': '.09 .09 .075'},
             'box', '.10 .16 .20 1')
    _housing(base, 'driving_camera_lens', DRIVING_CAMERA_POSITION, {'size': '.016 .048 .045'},
             'box', '.03 .04 .05 1')
    return _attach(base, DRIVING_CAMERA_FRAME, 'camera', DRIVING_IMAGE_TOPIC,
                   DRIVING_CAMERA_POSITION, DRIVING_CAMERA_PITCH, 15, f"""
        <camera>
          <horizontal_fov>1.35</horizontal_fov>
          <image><width>320</width><height>180</height><format>R8G8B8</format></image>
          <clip><near>0.10</near><far>25.0</far></clip>
          <camera_info_topic>{DRIVING_CAMERA_TOPIC}/camera_info</camera_info_topic>
          <optical_frame_id>{DRIVING_CAMERA_OPTICAL_FRAME}</optical_frame_id>
        </camera>
    """)


def add_forklift_sensors(world):
    """Add the rear scan head and both cameras to the forklift."""
    renderer = ET.SubElement(world, 'plugin', {
        'filename': 'gz-sim-sensors-system', 'name': 'gz::sim::systems::Sensors',
    })
    ET.SubElement(renderer, 'render_engine').text = 'ogre2'
    forklift = world.find("model[@name='warehouse_forklift']")
    base = forklift.find("link[@name='base_link']")
    carriage = forklift.find("link[@name='fork_carriage']")

    lx, ly, lz = LIDAR_POSITION
    _housing(base, 'rear_lidar_mount', (lx, ly, .68), {'radius': '.045', 'length': '.08'},
            'cylinder', '.12 .14 .16 1')
    _housing(base, 'rear_lidar_head', (lx, ly, lz-.025), {'radius': '.063', 'length': '.038'},
            'cylinder', '.08 .32 .47 1')
    cx, cy, cz = CAMERA_POSITION
    _housing(carriage, 'fork_camera_housing', (cx-.035, cy, cz), {'size': '.06 .085 .05'},
            'box', '.10 .16 .20 1')

    _attach(base, LIDAR_FRAME, 'gpu_lidar', LIDAR_TOPIC, LIDAR_POSITION, 0., 12, """
        <lidar>
          <scan>
            <horizontal>
              <samples>1081</samples><resolution>1</resolution>
              <min_angle>-3.14159265359</min_angle><max_angle>3.14159265359</max_angle>
            </horizontal>
            <vertical>
              <samples>1</samples><resolution>1</resolution>
              <min_angle>0</min_angle><max_angle>0</max_angle>
            </vertical>
          </scan>
          <range><min>0.08</min><max>22.0</max><resolution>0.01</resolution></range>
        </lidar>
    """)
    _attach(carriage, CAMERA_FRAME, 'rgbd_camera', CAMERA_TOPIC, CAMERA_POSITION, CAMERA_PITCH, 10, f"""
        <camera>
          <horizontal_fov>1.45</horizontal_fov>
          <image><width>640</width><height>360</height><format>R8G8B8</format></image>
          <clip><near>0.10</near><far>25.0</far></clip>
          <optical_frame_id>{CAMERA_OPTICAL_FRAME}</optical_frame_id>
        </camera>
    """)
    add_driving_camera(base)
