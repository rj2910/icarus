"""Bring up humanoid_streamlined: the same launch for mock hardware, MuJoCo and the real robot.

    ros2 launch icarus_bringup bringup.launch.py hardware:=mock     # no robot needed
    ros2 launch icarus_bringup bringup.launch.py hardware:=mujoco   # needs talos's mujoco_hardware_interface
    ros2 launch icarus_bringup bringup.launch.py hardware:=real     # needs kokalos (not written yet)

Only the ros2_control hardware plugin changes; the controllers, joint order and topics are the same.
Starts robot_state_publisher, the controller manager at 1 kHz, the joint state and IMU broadcasters,
the kp/kd/feedforward controllers, the trajectory controller (active) and the position controller
(inactive), then sends the gains. First power-on: hang the robot (gantry:=true, a hoist rated for
at least 60 kg) and keep gain_scale low.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

HARDWARE = ['mock', 'mujoco', 'real']


def generate_launch_description():
    args = [
        DeclareLaunchArgument('hardware', default_value='mock', choices=HARDWARE,
                              description='ros2_control hardware: mock, mujoco or real'),
        DeclareLaunchArgument('with_hands', default_value='false', choices=['true', 'false'],
                              description='Add the 12 finger joints (finger drive not designed yet)'),
        DeclareLaunchArgument('gantry', default_value='true', choices=['true', 'false'],
                              description='mujoco: hang the robot from the gantry scene'),
        DeclareLaunchArgument('viewer', default_value='false', choices=['true', 'false'],
                              description='mujoco: open the MuJoCo viewer'),
        DeclareLaunchArgument('can_interface', default_value='can0',
                              description='real: SocketCAN interface for the MyActuator bus'),
        DeclareLaunchArgument('gain_scale', default_value='',
                              description='Multiplier on the sim gains; default 1.0 in mujoco, '
                                          '0.3 otherwise'),
        DeclareLaunchArgument('send_gains', default_value='true', choices=['true', 'false']),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])


def launch_setup(context):
    cfg = {name: LaunchConfiguration(name).perform(context) for name in (
        'hardware', 'with_hands', 'gantry', 'viewer', 'can_interface', 'gain_scale', 'send_gains')}
    desc = FindPackageShare('icarus_description').perform(context)
    bringup = FindPackageShare('icarus_bringup').perform(context)
    scene = f"{desc}/mujoco/{'scene_gantry' if cfg['gantry'] == 'true' else 'scene_ros2_control'}.xml"

    robot_description = ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        f'{desc}/urdf/humanoid_streamlined.urdf.xacro',
        f" hardware:={cfg['hardware']}",
        f" with_hands:={cfg['with_hands']}",
        f" gantry:={cfg['gantry']}",
        f" viewer:={cfg['viewer']}",
        f" can_interface:={cfg['can_interface']}",
        f' scene_file:={scene}',
    ]), value_type=str)
    controllers = f'{bringup}/config/humanoid_streamlined_controllers.yaml'

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description}], output='screen')
    manager = Node(package='controller_manager', executable='ros2_control_node',
                   parameters=[controllers],
                   remappings=[('~/robot_description', '/robot_description')],
                   output='screen')

    def spawner(names, inactive=False):
        extra = ['--inactive'] if inactive else []
        return Node(package='controller_manager', executable='spawner',
                    arguments=[*names, '--controller-manager', '/controller_manager',
                               '--param-file', controllers, *extra],
                    output='screen')

    active = spawner(['joint_state_broadcaster', 'imu_sensor_broadcaster', 'body_kp_controller',
                      'body_kd_controller', 'body_feedforward_controller',
                      'body_trajectory_controller']
                     + (['hand_position_controller']
                        if cfg['with_hands'] == 'true' and cfg['hardware'] != 'mujoco' else []))
    inactive = spawner(['body_position_controller'], inactive=True)

    scale = cfg['gain_scale'] or ('1.0' if cfg['hardware'] == 'mujoco' else '0.3')
    gains = Node(package='icarus_bringup', executable='send_gains', output='screen',
                 parameters=[{'gain_scale': float(scale)}])

    nodes = [rsp, manager, active,
             RegisterEventHandler(OnProcessExit(target_action=active, on_exit=[inactive]))]
    if cfg['send_gains'] == 'true':
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=active, on_exit=[gains])))
    return nodes
