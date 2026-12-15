#!/usr/bin/env python3
"""make_drone_model.py — build sim/models/airmouse_iris from ArduPilot's iris_with_ardupilot.

Adds, on the iris body (iris_with_standoffs::base_link):
  * rplidar  : 360 deg 2D gpu_lidar, 360 samples, 10 Hz, 0.10-12 m  (RPLIDAR C1-like)
               mounted 0.30 m above the body so the scan plane clears the propellers
               -> gz topic /airmouse/scan
  * tfluna   : 1-beam gpu_lidar pointing straight down, 20 Hz, 0.05-8 m (TF-Luna-like)
               -> gz topic /airmouse/down_range
               -> ALSO fed into ArduPilot as rangefinder 1 (ArduPilotPlugin <sensor> -> JSON rng_1),
                  so the flight controller's EKF height comes from this simulated beam.

  * d435i    : (only in the second model, sim/models_cam/airmouse_iris, used with camera:=true)
               RGB-D camera like a RealSense D435i colour stream with depth aligned to it:
               424 x 240, 69 x 42 deg, 6 Hz, 0.2-6 m, on the nose, pitched 25 deg down
               -> gz topics /airmouse/d435i/image, /depth_image, /camera_info
               (25 deg: sees the floor from ~1 m ahead (survivors lie on it) and things at the drone's own
               height straight ahead. ASSUMED mounting - set CAM_* below to the real one.)

Re-run after updating ardupilot_gazebo:  python3 tools/make_drone_model.py
"""
import os
import re

SRC = os.path.expanduser('~/gz_ws/src/ardupilot_gazebo/models/iris_with_ardupilot/model.sdf')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'models', 'airmouse_iris')

INERTIAL = ('<inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')

SENSORS = f'''
    <!-- ===== AirMouse sensors (added by tools/make_drone_model.py) ===== -->
    <link name="lidar_link">
      <pose>0 0 0.30 0 0 0</pose>
      {INERTIAL}
      <visual name="lidar_puck">
        <geometry><cylinder><radius>0.04</radius><length>0.035</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <visual name="lidar_mast">
        <pose>0 0 -0.15 0 0 0</pose>
        <geometry><cylinder><radius>0.008</radius><length>0.27</length></cylinder></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
      <sensor name="rplidar" type="gpu_lidar">
        <topic>airmouse/scan</topic>
        <update_rate>10</update_rate>
        <always_on>1</always_on>
        <visualize>true</visualize>
        <lidar>
          <scan><horizontal>
            <samples>360</samples><resolution>1</resolution>
            <min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle>
          </horizontal></scan>
          <range><min>0.10</min><max>12.0</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.01</stddev></noise>
        </lidar>
      </sensor>
    </link>
    <joint name="lidar_joint" type="fixed">
      <parent>iris_with_standoffs::base_link</parent>
      <child>lidar_link</child>
    </joint>

    <link name="range_link">
      <pose>0 0 -0.03 0 1.5707963 0</pose>
      {INERTIAL}
      <visual name="tfluna_box">
        <geometry><box><size>0.02 0.035 0.02</size></box></geometry>
        <material><ambient>0.1 0.2 0.8 1</ambient><diffuse>0.1 0.2 0.8 1</diffuse></material>
      </visual>
      <sensor name="tfluna" type="gpu_lidar">
        <topic>airmouse/down_range</topic>
        <update_rate>20</update_rate>
        <always_on>1</always_on>
        <lidar>
          <scan><horizontal>
            <samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle>
          </horizontal></scan>
          <range><min>0.05</min><max>8.0</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.01</stddev></noise>
        </lidar>
      </sensor>
    </link>
    <joint name="range_joint" type="fixed">
      <parent>iris_with_standoffs::base_link</parent>
      <child>range_link</child>
    </joint>
'''

# camera mounting on the body (m, rad): must match the static TF in maze.launch.py and survivor/depth nodes
CAM_X, CAM_Z, CAM_PITCH = 0.12, 0.0, 0.4363
CAMERA = f'''
    <link name="camera_link">
      <pose>{CAM_X} 0 {CAM_Z} 0 {CAM_PITCH} 0</pose>
      {INERTIAL}
      <visual name="d435i_body">
        <geometry><box><size>0.025 0.09 0.025</size></box></geometry>
        <material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>
      </visual>
      <sensor name="d435i" type="rgbd_camera">
        <topic>airmouse/d435i</topic>
        <update_rate>6</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>1.2112</horizontal_fov>
          <image><width>424</width><height>240</height><format>R8G8B8</format></image>
          <clip><near>0.2</near><far>6.0</far></clip>
          <depth_camera><clip><near>0.2</near><far>6.0</far></clip></depth_camera>
        </camera>
      </sensor>
    </link>
    <joint name="camera_joint" type="fixed">
      <parent>iris_with_standoffs::base_link</parent>
      <child>camera_link</child>
    </joint>
'''

CONFIG = '''<?xml version="1.0"?>
<model>
  <name>AirMouse iris (RPLIDAR + TF-Luna)</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>iris_with_ardupilot + 360 deg 2D LiDAR + downward 1D LiDAR. Generated by tools/make_drone_model.py</description>
  <depend><model><uri>model://iris_with_standoffs</uri></model></depend>
</model>
'''


FRAME_SRC = os.path.expanduser('~/gz_ws/src/ardupilot_gazebo/models/iris_with_standoffs/model.sdf')
FRAME_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'models', 'airmouse_frame')


def make_frame():
    """Copy of iris_with_standoffs WITHOUT collision shapes on the spinning rotors.
    Spinning rotor discs touching a wall made Gazebo's physics crash (segfault, same spot every run, 2026-11-08).
    Body, arms and legs still collide. Wall proximity is tracked with the LiDAR instead (near-touch count in
    the mission report). Meshes still come from model://iris_with_standoffs."""
    sdf = open(FRAME_SRC).read()
    sdf, n = re.subn(r"\s*<collision name='collision'>.*?</collision>", '', sdf, flags=re.S)
    assert n == 4, f'expected 4 rotor collisions in iris_with_standoffs, found {n}'
    os.makedirs(FRAME_OUT, exist_ok=True)
    with open(os.path.join(FRAME_OUT, 'model.sdf'), 'w') as f:
        f.write(sdf)
    with open(os.path.join(FRAME_OUT, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model><name>AirMouse frame (iris, no rotor collisions)</name>'
                '<version>1.0</version><sdf version="1.9">model.sdf</sdf>'
                '<depend><model><uri>model://iris_with_standoffs</uri></model></depend></model>\n')


def main():
    make_frame()
    sdf = open(SRC).read()
    sdf, n = re.subn(r'<model name="iris_with_ardupilot">', '<model name="airmouse_iris">', sdf, count=1)
    assert n == 1, 'unexpected iris_with_ardupilot model.sdf layout'
    # use our frame copy, keeping the name "iris_with_standoffs" so every scoped joint/link name still matches
    sdf, n = re.subn(r'<include>\s*<uri>model://iris_with_standoffs</uri>\s*</include>',
                     '<include>\n      <uri>model://airmouse_frame</uri>\n      <name>iris_with_standoffs</name>\n    </include>',
                     sdf, count=1)
    assert n == 1, 'iris_with_standoffs include not found'
    # Feed the down LiDAR to ArduPilot as rangefinder 1 (JSON "rng_1" -> RNGFND1_TYPE=100).
    # The ArduPilotPlugin subscribes to range sensors listed inside its own <plugin> block.
    start = sdf.find('name="ArduPilotPlugin"')
    assert start > 0, 'ArduPilotPlugin not found in iris model'
    end = sdf.find('</plugin>', start)
    rng = ('\n      <!-- AirMouse: TF-Luna-like down LiDAR -> ArduPilot rangefinder 1 -->\n'
           '      <sensor><type>range</type><index>1</index><topic>/airmouse/down_range</topic></sensor>\n    ')
    sdf = sdf[:end] + rng + sdf[end:]
    idx = sdf.rfind('</model>')
    # two variants with the SAME model name: sim/models (no camera) and sim/models_cam (with the D435i).
    # maze.launch.py puts models_cam first on Gazebo's resource path when camera:=true.
    for out, extra in ((OUT, ''), (OUT.replace(os.sep + 'models' + os.sep, os.sep + 'models_cam' + os.sep), CAMERA)):
        os.makedirs(out, exist_ok=True)
        with open(os.path.join(out, 'model.sdf'), 'w') as f:
            f.write(sdf[:idx] + SENSORS + extra + '  ' + sdf[idx:])
        with open(os.path.join(out, 'model.config'), 'w') as f:
            f.write(CONFIG)
        print('wrote', os.path.abspath(out))


if __name__ == '__main__':
    main()
