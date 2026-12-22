"""Bring up humanoid_streamlined: the same launch for mock hardware, MuJoCo and the real robot.

    ros2 launch icarus_bringup bringup.launch.py hardware:=mock     # no robot needed
    ros2 launch icarus_bringup bringup.launch.py hardware:=mujoco   # needs talos's mujoco_hardware_interface
    ros2 launch icarus_bringup bringup.launch.py hardware:=real     # kokalos_hardware (kokalos_mock:=true: no robot)

mock and real are motor space (ankle_a/b, waist_a/b in place of the RSU joints), with the same joints
and interfaces, so the same controllers and the same theseus run on both:
  motor_trajectory_controller (active), motor_position_controller (inactive), hand_position_controller.
kokalos holds the motor gains (start-up kp 20, kd 1) and ramps them in when it enables.
mujoco is joint space (talos's plugin drives the MJCF, which has no cranks): body_* controllers,
the IMU broadcaster, and send_gains for the MIT kp/kd interfaces.
The controller manager runs at 500 Hz: 1 kHz does not fit six MIT motors on one 1 Mbit/s CAN line.
First power-on: hang the robot (a hoist rated for at least 60 kg) with torque off.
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
        DeclareLaunchArgument('kokalos_mock', default_value='false', choices=['true', 'false'],
                              description='real: run kokalos against its simulated buses'),
        DeclareLaunchArgument('gain_scale', default_value='1.0',
                              description='mujoco: multiplier on the sim gains'),
        DeclareLaunchArgument('send_gains', default_value='true', choices=['true', 'false'],
                              description='mujoco: send kp/kd to the MIT interfaces'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])


def launch_setup(context):
    cfg = {name: LaunchConfiguration(name).perform(context) for name in (
        'hardware', 'with_hands', 'gantry', 'viewer', 'kokalos_mock', 'gain_scale', 'send_gains')}
    sim = cfg['hardware'] == 'mujoco'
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
        f" kokalos_mock:={cfg['kokalos_mock']}",
        f' scene_file:={scene}',
    ]), value_type=str)
    controllers = (f'{bringup}/config/humanoid_streamlined_sim_controllers.yaml' if sim
                   else f'{bringup}/config/humanoid_streamlined_controllers.yaml')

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

    hands = cfg['with_hands'] == 'true' or cfg['hardware'] == 'real'  # kokalos always has them
    if sim:
        active = spawner(['joint_state_broadcaster', 'imu_sensor_broadcaster', 'body_kp_controller',
                          'body_kd_controller', 'body_feedforward_controller',
                          'body_trajectory_controller'])
        inactive = spawner(['body_position_controller'], inactive=True)
    else:
        active = spawner(['joint_state_broadcaster', 'motor_trajectory_controller']
                         + (['hand_position_controller'] if hands else []))
        inactive = spawner(['motor_position_controller'], inactive=True)

    nodes = [rsp, manager, active,
             RegisterEventHandler(OnProcessExit(target_action=active, on_exit=[inactive]))]
    if sim and cfg['send_gains'] == 'true':
        gains = Node(package='icarus_bringup', executable='send_gains', output='screen',
                     parameters=[{'gain_scale': float(cfg['gain_scale'])}])
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=active, on_exit=[gains])))
    return nodes
