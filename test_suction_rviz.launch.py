"""Preview the existing Fusion export in RViz with joint sliders, without a build."""
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def prepare_model(model_dir):
    """Resolve mesh paths directly so the export need not be installed as a package."""
    model_dir = Path(model_dir).expanduser().resolve()
    urdf = model_dir / 'urdf' / 'Warehouse_Robot_Suction_Test.urdf'
    robot = ET.parse(urdf).getroot()
    prefix = 'package://Warehouse_Robot_Suction_Test_description/'
    for mesh in robot.findall('.//mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith(prefix):
            local = model_dir / filename[len(prefix):]
            if not local.is_file():
                raise RuntimeError('Missing exported mesh: ' + str(local))
            mesh.set('filename', local.as_uri())
    # This launch is a joint visualization test, without hardware or physics.
    for control in list(robot.findall('ros2_control')):
        robot.remove(control)
    return ET.tostring(robot, encoding='unicode'), model_dir / 'rviz' / 'display.rviz'


def start_nodes(context):
    description, rviz_config = prepare_model(LaunchConfiguration('model_dir').perform(context))
    parameters = {'robot_description': ParameterValue(description, value_type=str), 'use_sim_time': False}
    state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher',
                           name='robot_state_publisher', parameters=[parameters], output='screen')
    sliders = Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
                   name='joint_state_publisher_gui', parameters=[parameters], output='screen')
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', str(rviz_config)], output='screen')
    return [state_publisher, sliders, rviz,
            RegisterEventHandler(OnProcessExit(target_action=rviz,
                                               on_exit=[Shutdown(reason='RViz closed')]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_dir',
            default_value='/mnt/c/Users/edvel/Downloads/Warehouse_Robot_Suction_Test_description',
            description='Directory containing the existing exported urdf, meshes, and rviz folders'),
        OpaqueFunction(function=start_nodes),
    ])
