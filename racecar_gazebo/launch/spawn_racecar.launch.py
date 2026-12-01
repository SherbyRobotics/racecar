import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from xml.dom.minidom import Document


def launch_setup(context, *args, **kwargs):
    # Get launch arguments
    prefix = LaunchConfiguration('prefix').perform(context)
    use_joy = LaunchConfiguration('use_joy').perform(context).lower() == "true"

    # Package Directories
    racecar_description = get_package_share_directory('racecar_description')
    racecar_navigation = get_package_share_directory('racecar_navigation')

    # Parse robot description from xacro
    robot_description_file = os.path.join(racecar_description, 'urdf', 'racecar.xacro')
    robot_description_config = xacro.process_file(robot_description_file)
    assert isinstance(robot_description_config, Document)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # Ros2 bridge
    bridge_config = os.path.join(racecar_description, 'config', 'ros_bridge.yaml')

    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    # Bridge 
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
        namespace=prefix
    )
    
    # Bridge image 
    imageBridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/racecar/camera'],
        output='screen'
    )

    # Spawn
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-entity', 'robot',
            '-topic', 'robot_description',
        ],
        output='screen',
    )

    cmd_vel_arb = Node(
        package='racecar_bringup',
        executable='cmd_vel_arbitration',
        parameters=[
            {'bypass_joy': not use_joy},
            {'controller_mapping': LaunchConfiguration('controller_mapping')},
        ],
        remappings=[(f'/{prefix}/cmd_vel_output', f'/{prefix}/cmd_vel'),
                    ('/racecar/cmd_vel_abtr_0','/racecar/cmd_vel_abtr_ssc')],
        namespace=prefix
    )

    state_space_converter = Node(
        package='racecar_gazebo',
        executable='state_space_converter',
        parameters=[{'wheelbase': 0.325},
            {'track_width': 0.22},
            {'max_steering': 0.667},
            {'invert_steering': False}],
        remappings=[('cmd_in', '/racecar/cmd_vel_abtr_0'),('cmd_out', '/racecar/cmd_vel_abtr_ssc'),],
        namespace=prefix
    )

    joystick = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{'deadzone': 0.2},
                    {'autorepeat_rate': 0.0},
                    {'coalesce_interval': 0.01}],
        namespace=prefix,
        condition=IfCondition(LaunchConfiguration('use_joy'))
    )


    teleop = Node(
            package='racecar_teleop',
            executable='slash_teleop',
            name='racecar_teleop',
            parameters=[
                {'controller_mapping': LaunchConfiguration('controller_mapping')}
            ],
            remappings=[(f'/{prefix}/ctl_ref', f'/{prefix}/cmd_vel_abtr_0')],
            namespace=prefix,
            condition=IfCondition(LaunchConfiguration('use_joy'))
    )


    kalmanFilter = IncludeLaunchDescription(
                        PythonLaunchDescriptionSource([os.path.join(racecar_navigation, 'launch', 'kalmanFilter.launch.py')]),
                        launch_arguments={"odom_topic":f'/{prefix}/odom/filtered',
                                          "use_sim_time":"True"}.items()
                    )

    return [
        robot_state_publisher,
        bridge,
        imageBridge,
        spawn,
        cmd_vel_arb,
        state_space_converter,
        joystick,
        teleop,
        kalmanFilter
    ]

def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument('prefix', default_value='racecar'),
        DeclareLaunchArgument('use_joy', default_value='True', description="launch joy related node"),
        DeclareLaunchArgument(
            'controller_mapping',
            default_value='f710_dinput',
            choices=['f710_dinput', 'xbox', 'ps4'],
            description='Controller input mapping for teleoperation',
        ),
        OpaqueFunction(function=launch_setup)
    ])

if __name__ == '__main__':
    generate_launch_description()
