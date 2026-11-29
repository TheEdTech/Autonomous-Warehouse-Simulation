"""Gazebo Harmonic drive/arm test with pose-gated simulated suction attachment."""
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARM_JOINTS = ['arm_yaw_joint', 'shoulder_joint', 'elbow_joint', 'wrist_pitch_joint', 'wrist_roll_joint']


def prepare_robot(model_dir):
    model_dir = Path(model_dir).expanduser().resolve()
    robot = ET.parse(model_dir / 'urdf' / 'Warehouse_Robot_Suction_Test.urdf').getroot()
    robot.set('name', 'suction_robot')
    for mesh in robot.findall('.//mesh'):
        uri = mesh.get('filename', '')
        prefix = 'package://Warehouse_Robot_Suction_Test_description/'
        if uri.startswith(prefix):
            local = model_dir / uri[len(prefix):]
            if not local.is_file():
                raise RuntimeError('Missing exported mesh: ' + str(local))
            mesh.set('filename', local.as_uri())
    for old in list(robot.findall('ros2_control')) + list(robot.findall('gazebo')):
        robot.remove(old)

    # The CAD export assumes solid steel, totaling about 468 kg. These are
    # explicitly approximate test masses, not measured physical hardware data.
    masses = {'base_link': 35.0, 'arm_base_link': 4.0, 'upper_arm_link': 3.0,
              'forearm_link': 2.0, 'wrist_pitch_link': 0.8, 'suction_tool_link': 0.5}
    for link in robot.findall('link'):
        name = link.get('name')
        mass_node = link.find('inertial/mass')
        old_mass = float(mass_node.get('value'))
        new_mass = 1.5 if 'wheel' in name else masses[name]
        mass_node.set('value', str(new_mass))
        inertia = link.find('inertial/inertia')
        for key, value in list(inertia.attrib.items()):
            inertia.set(key, str(float(value) * new_mass / old_mass))
        if 'wheel' in name:
            # Simple cylindrical contact geometry avoids a faceted mesh tyre.
            for old in list(link.findall('collision')):
                link.remove(old)
            collision = ET.SubElement(link, 'collision')
            ET.SubElement(collision, 'origin', xyz='0 0 0', rpy='0 0 0')
            geometry = ET.SubElement(collision, 'geometry')
            ET.SubElement(geometry, 'cylinder', radius='0.08', length='0.067')
            gz = ET.SubElement(robot, 'gazebo', reference=name)
            ET.SubElement(gz, 'mu1').text = '0.7'
            ET.SubElement(gz, 'mu2').text = '0.7'
        else:
            gz = ET.SubElement(robot, 'gazebo', reference=name)
        ET.SubElement(gz, 'selfCollide').text = 'false'
    for joint in robot.findall('joint'):
        damping = '0.01' if 'wheel' in joint.get('name') else '0.3'
        ET.SubElement(joint, 'dynamics', damping=damping, friction='0.0')
        if 'wheel' in joint.get('name'):
            joint.find('limit').set('velocity', '6.0')

    gz = ET.SubElement(robot, 'gazebo')
    drive = ET.SubElement(gz, 'plugin', filename='gz-sim-diff-drive-system', name='gz::sim::systems::DiffDrive')
    for joint in ['front_left_wheel_joint', 'rear_left_wheel_joint']:
        ET.SubElement(drive, 'left_joint').text = joint
    for joint in ['front_right_wheel_joint', 'rear_right_wheel_joint']:
        ET.SubElement(drive, 'right_joint').text = joint
    for tag, value in {'wheel_separation': 0.53, 'wheel_radius': 0.08,
                       'topic': '/cmd_vel', 'odom_topic': '/odom', 'tf_topic': '/tf',
                       'frame_id': 'odom', 'child_frame_id': 'base_link',
                       'odom_publish_frequency': 30, 'max_linear_velocity': 0.20,
                       'min_linear_velocity': -0.20, 'max_angular_velocity': 0.5,
                       'min_angular_velocity': -0.5, 'max_linear_acceleration': 0.15,
                       'min_linear_acceleration': -0.15, 'max_angular_acceleration': 0.3,
                       'min_angular_acceleration': -0.3}.items():
        ET.SubElement(drive, tag).text = str(value)
    publisher = ET.SubElement(gz, 'plugin', filename='gz-sim-joint-state-publisher-system',
                              name='gz::sim::systems::JointStatePublisher')
    ET.SubElement(publisher, 'topic').text = '/joint_states'
    ET.SubElement(publisher, 'update_rate').text = '50'
    base_pose = ET.SubElement(gz, 'plugin', filename='gz-sim-pose-publisher-system',
                             name='gz::sim::systems::PosePublisher')
    for tag, value in {'publish_model_pose': 'true', 'publish_link_pose': 'false',
                       'publish_nested_model_pose': 'false', 'publish_visual_pose': 'false',
                       'publish_collision_pose': 'false', 'publish_sensor_pose': 'false',
                       'use_pose_vector_msg': 'true', 'static_publisher': 'false',
                       'update_frequency': '30', 'topic': '/test_robot/pose'}.items():
        ET.SubElement(base_pose, tag).text = value
    for name in ARM_JOINTS:
        plugin = ET.SubElement(gz, 'plugin', filename='gz-sim-joint-position-controller-system',
                               name='gz::sim::systems::JointPositionController')
        for tag, value in {'joint_name': name, 'topic': '/arm/' + name + '/cmd_pos',
                           'initial_position': 0, 'p_gain': 400 if name in ['shoulder_joint', 'elbow_joint'] else 150,
                           'i_gain': 5, 'd_gain': 20 if name in ['shoulder_joint', 'elbow_joint'] else 8,
                           'i_max': 10, 'i_min': -10, 'cmd_max': 100, 'cmd_min': -100}.items():
            ET.SubElement(plugin, tag).text = str(value)
    attachment_library = Path(__file__).resolve().parent / 'build' / 'libSuctionAttachment.so'
    if not attachment_library.is_file():
        raise RuntimeError('Build the suction plugin first: source /opt/ros/jazzy/setup.bash; '
                           'cmake -S . -B build && cmake --build build -j2, '
                           'from the gazebo_suction_test directory. Missing: ' + str(attachment_library))
    ET.SubElement(gz, 'plugin', filename=str(attachment_library),
                  name='warehouse_test::SuctionAttachment')
    return ET.tostring(robot, encoding='unicode')


def start(context):
    model_dir = LaunchConfiguration('model_dir').perform(context)
    description = prepare_robot(model_dir)
    tmp = Path(tempfile.mkdtemp(prefix='suction_gazebo_test_'))
    robot_file = tmp / 'robot.urdf'
    robot_file.write_text(description, encoding='utf-8')
    world = Path(LaunchConfiguration('world').perform(context)).expanduser().resolve()
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-v 3 ' + str(world), 'on_exit_shutdown': 'true'}.items())
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(description, value_type=str), 'use_sim_time': True}],
                 output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'box_test', '-name', 'suction_robot', '-file', str(robot_file),
                            '-x', '0', '-y', '0', '-z', '0.008'], output='screen')
    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                   '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                   '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                   '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist']
    bridge_args += ['/arm/' + j + '/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double' for j in ARM_JOINTS]
    bridge_args += ['/suction/enable@std_msgs/msg/Bool]gz.msgs.Boolean',
                    '/suction/attached@std_msgs/msg/Bool[gz.msgs.Boolean',
                    '/suction/debug@std_msgs/msg/String[gz.msgs.StringMsg',
                    '/test_box/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                    '/test_robot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge_args, output='screen')
    return [gazebo, state, bridge, TimerAction(period=2.0, actions=[spawn])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_dir',
            default_value='/mnt/c/Users/edvel/Downloads/Warehouse_Robot_Suction_Test_description'),
        DeclareLaunchArgument('world', default_value=str(Path(__file__).resolve().with_name('empty_box_test.sdf'))),
        OpaqueFunction(function=start),
    ])
