"""GPS-denied maze mission in simulation (SIM ONLY).

  Gazebo (maze world, iris + 2D LiDAR + down LiDAR)
  ArduCopter SITL: GPS off, optical flow + rangefinder (sim/ardupilot/gps_denied_flow.parm)
  MAVROS (velocity setpoints in BODY frame)
  ros_gz_bridge -> scan_relay -> /scan ; odom_tf -> odom->base_link ; slam_toolbox -> /map
  safety_filter, ekf_monitor (flow mode), maze_explorer (DFS + backtracking mission)

  ros2 launch airmouse maze.launch.py                          # 15x15 NIDAR arena, Gazebo window
  ros2 launch airmouse maze.launch.py world:=maze_6x6           # small test maze
  ros2 launch airmouse maze.launch.py gui:=false rviz:=true     # no Gazebo window, watch the map in RViz
  ros2 launch airmouse maze.launch.py explore:=false            # everything except the autonomous mission
  ros2 launch airmouse maze.launch.py sitl:=false               # you start ArduPilot SITL in your own terminal
  ros2 launch airmouse maze.launch.py camera:=true              # + forward RGB-D camera (D435i-like):
                                                                #   low obstacles from depth, survivor detection
"""
import json
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node

HOME = os.path.expanduser('~')
WS = os.path.join(HOME, 'airmouse_ws')
ARDUPILOT = os.path.join(HOME, 'ardupilot')
GZ_PLUGIN = os.path.join(HOME, 'gz_ws', 'src', 'ardupilot_gazebo')


def mavros_config():
    """apm_config.yaml with setpoint_velocity in BODY_NED (x forward, y left in ROS)."""
    src = os.path.join(get_package_share_directory('mavros'), 'launch', 'apm_config.yaml')
    txt = open(src).read()
    old = '/**/setpoint_velocity:\n  ros__parameters:\n    mav_frame: LOCAL_NED'
    assert old in txt, 'mavros apm_config.yaml layout changed — update maze.launch.py'
    txt = txt.replace(old, old.replace('LOCAL_NED', 'BODY_NED'))
    path = os.path.join(tempfile.gettempdir(), 'airmouse_mavros_apm_config.yaml')
    open(path, 'w').write(txt)
    return path


def setup(context):
    world = context.launch_configurations['world'].replace('.sdf', '')
    gui = context.launch_configurations['gui'] == 'true'
    rviz = context.launch_configurations['rviz'] == 'true'
    explore = context.launch_configurations['explore'] == 'true'
    run_sitl = context.launch_configurations['sitl'] == 'true'
    camera = context.launch_configurations['camera'] == 'true'
    survivors = camera and context.launch_configurations['survivors'] == 'true'
    share =get_package_share_directory('airmouse')
    params = os.path.join(share, 'config', 'maze_params.yaml')
    worlds = os.path.join(WS, 'sim', 'worlds')
    arena = os.path.join(worlds, world + '.arena.json')
    truth = os.path.join(worlds, world + '.truth.json')
    if not os.path.exists(arena):
        raise RuntimeError(f'{arena} not found — generate it: python3 ~/airmouse_ws/tools/make_maze.py --name {world}')

    gz_env = {
        'GZ_VERSION': 'harmonic',
        'GZ_SIM_SYSTEM_PLUGIN_PATH': os.path.join(GZ_PLUGIN, 'build'),
        # camera:=true -> the drone model WITH the RGB-D camera (same model name, found first on the path)
        'GZ_SIM_RESOURCE_PATH': ':'.join(([os.path.join(WS, 'sim', 'models_cam')] if camera else []) +
                                         [os.path.join(WS, 'sim', 'models'), worlds,
                                          os.path.join(GZ_PLUGIN, 'models')]),
    }
    # Gazebo SERVER (physics + sensors) and GUI as separate processes:
    #  * server with software GL: under WSL the GPU driver leaks memory while rendering the GPU LiDARs
    #    (~55 MB/min -> segfault at ~520 s sim time). Software GL: flat memory, sim even a bit faster.
    #  * GUI keeps the GPU (smooth 3D window); it only draws, it renders no sensors.
    sw = context.launch_configurations['sw_render'] == 'true'
    server_env = dict(gz_env, **({'LIBGL_ALWAYS_SOFTWARE': '1'} if sw else {}))
    gazebo = [ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v1', world + '.sdf'],
                             additional_env=server_env, output='screen')]
    if gui:
        gazebo.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v1'], additional_env=gz_env, output='screen'))

    sitl = ExecuteProcess(
        cmd=[os.path.join(ARDUPILOT, 'Tools', 'autotest', 'sim_vehicle.py'),
             '-v', 'ArduCopter', '-f', 'gazebo-iris', '--model', 'JSON', '--no-rebuild', '-w',
             '--add-param-file=' + os.path.join(WS, 'sim', 'ardupilot', 'gps_denied_flow.parm'),
             '--out=udp:127.0.0.1:14551',
             # --streamrate=-1: MAVProxy must NOT set the stream rates. At its default it re-requests 4 Hz
             # every few seconds, so the FC position reached ROS only ~5x per simulated second (10 cm steps
             # at 0.5 m/s, measured 2026-11-10). The rates now come from MAV1_* in gps_denied_flow.parm
             # (position + attitude 30 Hz, the rest 4 Hz).
             '--mavproxy-args=--daemon --non-interactive --retries 60 --streamrate=-1'],
        cwd=ARDUPILOT, output='screen',
        additional_env={'PATH': os.path.join(HOME, '.local', 'bin') + ':' + os.environ.get('PATH', '')})

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(get_package_share_directory('mavros'), 'launch', 'node.launch')),
        launch_arguments={
            'fcu_url': 'udp://:14551@', 'gcs_url': '', 'tgt_system': '1', 'tgt_component': '1',
            'pluginlists_yaml': os.path.join(get_package_share_directory('mavros'), 'launch', 'apm_pluginlists.yaml'),
            'config_yaml': mavros_config()}.items())

    cam_bridge, cam_remap = [], []
    if camera:
        # same topic names as realsense2_camera with align_depth enabled, so the nodes run unchanged on the drone
        cam_bridge = ['/airmouse/d435i/image@sensor_msgs/msg/Image[gz.msgs.Image',
                      '/airmouse/d435i/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                      '/airmouse/d435i/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
        cam_remap = [('/airmouse/d435i/image', '/camera/color/image_raw'),
                     ('/airmouse/d435i/depth_image', '/camera/aligned_depth_to_color/image_raw'),
                     ('/airmouse/d435i/camera_info', '/camera/color/camera_info')]
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='log',
                  arguments=['/airmouse/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                             '/airmouse/down_range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', *cam_bridge,
                             # SIM ONLY, for checking: Gazebo's true poses (tools/pose_truth.py). Nothing
                             # in the mission reads this.
                             f'/world/{world}/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
                  remappings=[(f'/world/{world}/dynamic_pose/info', '/sim_truth/poses')] + cam_remap)
    static_tfs = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_laser', output='log',
             arguments=['--x', '0', '--y', '0', '--z', '0.30', '--frame-id', 'base_link', '--child-frame-id', 'laser_link']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_range', output='log',
             arguments=['--x', '0', '--y', '0', '--z', '-0.03', '--pitch', '1.5708',
                        '--frame-id', 'base_link', '--child-frame-id', 'range_link']),
    ]
    ours = [
        Node(package='airmouse', executable='scan_relay', name='scan_relay', output='screen'),
        Node(package='airmouse', executable='odom_tf', name='odom_tf', output='screen'),
        Node(package='airmouse', executable='safety_filter', name='safety_filter', output='screen',
             parameters=[params, {'scan_topic': '/scan_fused' if camera else '/scan'}]),
        Node(package='airmouse', executable='ekf_monitor', name='ekf_monitor', parameters=[params], output='screen'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='log',
             parameters=[os.path.join(share, 'config', 'slam_toolbox.yaml')]),
    ]
    later = []
    if camera:
        # camera mounting: must match CAM_* in tools/make_drone_model.py (and the real mount on the drone)
        cam = {'cam_x': 0.12, 'cam_z': 0.0, 'cam_pitch': 0.4363}
        size = json.load(open(arena))['size']
        static_tfs.append(Node(package='tf2_ros', executable='static_transform_publisher', name='tf_camera', output='log',
                               arguments=['--x', str(cam['cam_x']), '--z', str(cam['cam_z']), '--pitch', str(cam['cam_pitch']),
                                          '--frame-id', 'base_link', '--child-frame-id', 'camera_link']))
        ours.append(Node(package='airmouse', executable='depth_obstacles', name='depth_obstacles', output='screen',
                         parameters=[cam]))
        if survivors:
            ours.append(Node(package='airmouse', executable='survivor_detector', name='survivor_detector', output='screen',
                             parameters=[cam, {'arena_w': size[0], 'arena_h': size[1]}]))
    if explore:
        later.append(Node(package='airmouse', executable='maze_explorer', name='maze_explorer', output='screen',
                          parameters=[params, {'arena_file': arena, 'truth_file': truth, 'gz_markers': gui,
                                               'avoid_scan_topic': '/scan_fused' if camera else '',
                                               'look_first': bool(camera and survivors),
                                               'face_travel': context.launch_configurations['face_travel']}]))
    if rviz:
        later.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                          arguments=['-d', os.path.join(share, 'rviz', 'maze.rviz')]))

    return [
        *gazebo,
        TimerAction(period=10.0, actions=[sitl] if run_sitl else []),
        TimerAction(period=20.0, actions=[mavros, bridge] + static_tfs + ours),
        TimerAction(period=25.0, actions=later),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='nidar_15x15', description='world name in ~/airmouse_ws/sim/worlds'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false', description='RViz with live SLAM map + grid'),
        DeclareLaunchArgument('explore', default_value='true', description='run the autonomous mission'),
        DeclareLaunchArgument('sw_render', default_value='true',
                              description='Gazebo server with software GL (avoids the WSL GPU-driver memory leak)'),
        DeclareLaunchArgument('face_travel', default_value='new',
                              description="camera heading: off | new (face each new cell) | all"),
        DeclareLaunchArgument('camera', default_value='false',
                              description='forward RGB-D camera (D435i-like): low obstacles from depth'),
        DeclareLaunchArgument('survivors', default_value='true',
                              description='with camera:=true: also run the survivor detector'),
        DeclareLaunchArgument('sitl', default_value='true',
                              description='start ArduPilot SITL here; false = you run sim_vehicle.py yourself '
                                          '(see docs/GUIDE.md) and get the MAVProxy prompt'),
        OpaqueFunction(function=setup),
    ])
