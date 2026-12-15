"""Full SITL stack: Gazebo Harmonic + ArduCopter SITL + MAVROS + safety_filter.

  ros2 launch airmouse sim.launch.py                 # with Gazebo window
  ros2 launch airmouse sim.launch.py gui:=false      # headless
  ros2 launch airmouse sim.launch.py world:=iris_runway.sdf   # original world with gimbal camera

Then, in another terminal:  ~/airmouse_ws/tools/takeoff.sh
SIM ONLY — never point this at a real flight controller.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOME = os.path.expanduser('~')
ARDUPILOT = os.path.join(HOME, 'ardupilot')
GZ_PLUGIN = os.path.join(HOME, 'gz_ws', 'src', 'ardupilot_gazebo')


def generate_launch_description():
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    params = os.path.join(get_package_share_directory('airmouse'), 'config', 'params.yaml')
    mavros_launch = os.path.join(get_package_share_directory('mavros'), 'launch', 'apm.launch')

    gz_env = {
        'GZ_VERSION': 'harmonic',
        'GZ_SIM_SYSTEM_PLUGIN_PATH': os.path.join(GZ_PLUGIN, 'build'),
        'GZ_SIM_RESOURCE_PATH': ':'.join([os.path.join(GZ_PLUGIN, 'models'),
                                          os.path.join(GZ_PLUGIN, 'worlds'),
                                          os.path.join(HOME, 'airmouse_ws', 'sim', 'worlds')]),
    }

    gazebo_gui = ExecuteProcess(cmd=['gz', 'sim', '-r', '-v1', world],
                                additional_env=gz_env, output='screen', condition=IfCondition(gui))
    gazebo_headless = ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v1', world],
                                     additional_env=gz_env, output='screen', condition=UnlessCondition(gui))

    sitl = ExecuteProcess(
        cmd=[os.path.join(ARDUPILOT, 'Tools', 'autotest', 'sim_vehicle.py'),
             '-v', 'ArduCopter', '-f', 'gazebo-iris', '--model', 'JSON', '--no-rebuild',
             '--out=udp:127.0.0.1:14551',
             # sim_vehicle gives MAVProxy only 5 connect retries; with the Gazebo GUI starting on
             # WSL the SITL binary can be slower than that -> MAVProxy quits -> whole SITL exits.
             '--mavproxy-args=--daemon --non-interactive --retries 60'],
        cwd=ARDUPILOT,
        additional_env={'PATH': os.path.join(HOME, '.local', 'bin') + ':' + os.environ.get('PATH', '')},
        output='screen',
        respawn=True, respawn_delay=5.0)  # if SITL still dies, restart it instead of leaving MAVROS orphaned

    mavros = IncludeLaunchDescription(AnyLaunchDescriptionSource(mavros_launch),
                                      launch_arguments={'fcu_url': 'udp://:14551@'}.items())

    safety = Node(package='airmouse', executable='safety_filter', name='safety_filter',
                  parameters=[params], output='screen')

    ekf = Node(package='airmouse', executable='ekf_monitor', name='ekf_monitor', output='screen')

    return LaunchDescription([
        # airmouse_test.sdf = iris_runway with the camera-free iris (gimbal camera costs ~2x sim speed on WSL)
        DeclareLaunchArgument('world', default_value='airmouse_test.sdf'),
        DeclareLaunchArgument('gui', default_value='true'),
        gazebo_gui, gazebo_headless,
        TimerAction(period=10.0, actions=[sitl]),   # let Gazebo (esp. GUI) finish loading first
        TimerAction(period=20.0, actions=[mavros, safety, ekf]),
    ])
