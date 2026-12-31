import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('jork_arm_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    xacro_file = os.path.join(pkg, 'urdf', 'jork_arm.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'sorting_cell.sdf')
    rviz_file = os.path.join(pkg, 'rviz', 'view_arm.rviz')

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=str(Path(pkg).parent.resolve())
    )

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration('gui'), "' == 'true' and '",
                LaunchConfiguration('headless'), "' != 'true'",
            ])
        ),
    )

    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r -s {world_file}'}.items(),
        condition=IfCondition(LaunchConfiguration('headless')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'jork_arm',
            '-topic', 'robot_description',
            '-z', '0.0',
        ],
    )

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/jork_arm/joint_1/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/jork_arm/joint_2/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/jork_arm/joint_3/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/jork_arm/joint_4/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/jork_arm/finger_left/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/jork_arm/finger_right/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
    ]
    for pid in range(1, 16):
        bridge_args.append(f'/conveyor/puck_{pid}/cmd_x@std_msgs/msg/Float64]gz.msgs.Double')
        bridge_args.append(f'/conveyor/puck_{pid}/cmd_y@std_msgs/msg/Float64]gz.msgs.Double')
        bridge_args.append(f'/jork_arm/grasp/part_{pid:02d}/attach@std_msgs/msg/Empty]gz.msgs.Empty')
        bridge_args.append(f'/jork_arm/grasp/part_{pid:02d}/detach@std_msgs/msg/Empty]gz.msgs.Empty')
        bridge_args.append(f'/jork_arm/grasp/part_{pid:02d}/state@std_msgs/msg/String[gz.msgs.StringMsg')

    startup_detach_script = """
import sys
import threading
import time
from gz.transport13 import Node
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.stringmsg_pb2 import StringMsg

node = Node()
lock = threading.Lock()
states = {}
sim_t = [0.0]

def on_clock(msg):
    with lock:
        sim_t[0] = msg.sim.sec + msg.sim.nsec * 1e-9

def make_cb(name):
    def _cb(msg):
        with lock:
            states[name] = msg.data
    return _cb

node.subscribe(Clock, '/clock', on_clock)
pubs = {}
for i in range(1, 16):
    name = f'part_{i:02d}'
    node.subscribe(StringMsg, f'/jork_arm/grasp/{name}/state', make_cb(name))
    pubs[name] = node.advertise(f'/jork_arm/grasp/{name}/detach', Empty)

deadline = time.monotonic() + 20.0
msg = Empty()
sent_after_ready = False
while time.monotonic() < deadline:
    with lock:
        t = sim_t[0]
        pending = [n for n in pubs if states.get(n) != 'detached']
    if sent_after_ready and not pending:
        print(f'[startup_detach] All 15 parts confirmed detached at sim={t:.3f}s', flush=True)
        sys.exit(0)
    if t >= 0.02:
        sent_after_ready = True
        for n in pending:
            pubs[n].publish(msg)
    time.sleep(0.2)

with lock:
    rem = [n for n in pubs if states.get(n) != 'detached']
print(f'[startup_detach] Timeout waiting for detach; pending={",".join(rem)}', file=sys.stderr, flush=True)
sys.exit(0 if not rem else 1)
"""

    startup_detach = ExecuteProcess(
        cmd=['python3', '-c', startup_detach_script],
        output='screen',
    )

    detach_on_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[startup_detach])
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=bridge_args,
    )

    sorter_node = Node(
        package='jork_arm_description',
        executable='vision_sorting_cell.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'allow_metadata_fallback': LaunchConfiguration('allow_metadata_fallback'),
        }],
        condition=IfCondition(LaunchConfiguration('run_sorter')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('run_sorter', default_value='false'),
        DeclareLaunchArgument('allow_metadata_fallback', default_value='false'),
        gz_resource_path,
        gazebo_gui,
        gazebo_headless,
        robot_state_publisher,
        spawn,
        detach_on_spawn,
        bridge,
        sorter_node,
        rviz_node,
    ])
