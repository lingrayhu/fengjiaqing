"""Gazebo Classic robot model and Nav2 parameters."""

from pathlib import Path

import yaml

LASER_HEIGHT = 0.132
LASER_MIN_RANGE = 0.12

ROBOT_MODEL = 'turtlebot3_waffle_pi'


def _mesh_dir():
    """Locate the bundled open-source TurtleBot3 Waffle Pi mesh assets."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('dual_inspection')) / 'models' / ROBOT_MODEL
        if share.is_dir():
            return share.resolve()
    except Exception:
        pass
    return (Path(__file__).resolve().parent.parent / 'models' / ROBOT_MODEL).resolve()


def make_robot(directory, name, color, namespaced_tf=True):
    """Generate a TurtleBot3 Waffle Pi (Apache-2.0, ROBOTIS) Gazebo Classic SDF."""
    tf_remap = '<remapping>/tf:=tf</remapping>' if namespaced_tf else ''
    meshes = _mesh_dir()
    base_mesh = (meshes / 'waffle_pi_base.stl').as_uri()
    lidar_mesh = (meshes / 'lds.stl').as_uri()
    left_mesh = (meshes / 'left_tire.stl').as_uri()
    right_mesh = (meshes / 'right_tire.stl').as_uri()
    wheel = '''    <joint name="{side}_wheel_joint" type="revolute">
      <pose relative_to="base_link">0 {y} 0.033 -1.57 0 0</pose>
      <parent>base_link</parent><child>{side}_wheel_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      <dynamics><damping>0.01</damping><friction>0.0</friction></dynamics>
    </joint>
    <link name="{side}_wheel_link">
      <pose relative_to="{side}_wheel_joint">0 0 0 0 0 0</pose>
      <inertial><pose>0 0 0 0 0 0</pose><mass>0.0285</mass>
        <inertia><ixx>1.12e-5</ixx><iyy>1.12e-5</iyy><izz>2.07e-5</izz></inertia></inertial>
      <collision name="{side}_wheel_collision">
        <geometry><cylinder><radius>0.033</radius><length>0.018</length></cylinder></geometry>
        <surface><friction><ode><mu>100000</mu><mu2>100000</mu2></ode></friction></surface>
      </collision>
      <visual name="{side}_wheel_visual">
        <pose>0 0 0 1.57 0 0</pose>
        <geometry><mesh><uri>{mesh}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
        <material><ambient>0.07 0.09 0.12 1</ambient><diffuse>0.07 0.09 0.12 1</diffuse></material>
      </visual>
    </link>'''
    wheels = '\n'.join(
        wheel.format(side=side, y=y, mesh=mesh)
        for side, y, mesh in (('left', 0.144, left_mesh), ('right', -0.144, right_mesh))
    )
    (Path(directory) / f'{name}.sdf').write_text(f'''<?xml version="1.0"?>
<sdf version="1.7"><model name="{name}">
  <link name="base_link">
    <inertial><pose>-0.006056 0 0.019264 0 0 0</pose><mass>1.49691</mass>
      <inertia><ixx>0.0133097</ixx><iyy>0.0139133</iyy><izz>0.018379</izz></inertia></inertial>
    <collision name="base_collision"><pose>-0.064 0 0.057 0 0 0</pose>
      <geometry><box><size>0.266 0.266 0.094</size></box></geometry></collision>
    <collision name="lidar_collision"><pose>-0.049 0 0.1255 0 0 0</pose>
      <geometry><cylinder><length>0.0315</length><radius>0.055</radius></cylinder></geometry></collision>
    <collision name="caster_left_collision"><pose>-0.177 0.064 0.005 -1.57 0 0</pose>
      <geometry><box><size>0.03 0.009 0.02</size></box></geometry>
      <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface></collision>
    <collision name="caster_right_collision"><pose>-0.177 -0.064 0.005 -1.57 0 0</pose>
      <geometry><box><size>0.03 0.009 0.02</size></box></geometry>
      <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface></collision>
    <visual name="base_visual"><pose>-0.064 0 0.01 0 0 0</pose>
      <geometry><mesh><uri>{base_mesh}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
      <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
    <visual name="lidar_visual"><pose>-0.064 0 0.132 0 0 0</pose>
      <geometry><mesh><uri>{lidar_mesh}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
      <material><ambient>0.18 0.19 0.21 1</ambient><diffuse>0.18 0.19 0.21 1</diffuse></material></visual>
    <sensor name="lidar" type="ray"><pose>-0.064 0 0.132 0 0 0</pose><always_on>true</always_on>
      <visualize>false</visualize><update_rate>12</update_rate>
      <ray><scan><horizontal><samples>360</samples>
      <min_angle>-3.141593</min_angle><max_angle>3.141593</max_angle></horizontal></scan>
      <range><min>0.12</min><max>10.0</max><resolution>0.01</resolution></range></ray>
      <plugin name="{name}_lidar" filename="libgazebo_ros_ray_sensor.so">
        <ros><namespace>/{name}</namespace><remapping>~/out:=scan</remapping></ros>
        <output_type>sensor_msgs/LaserScan</output_type><frame_name>{name}/laser</frame_name>
      </plugin>
    </sensor>
  </link>
{wheels}
  <plugin name="{name}_drive" filename="libgazebo_ros_diff_drive.so">
    <ros><namespace>/{name}</namespace>{tf_remap}</ros>
    <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
    <wheel_separation>0.288</wheel_separation><wheel_diameter>0.066</wheel_diameter>
    <max_wheel_torque>20.0</max_wheel_torque><max_wheel_acceleration>8.0</max_wheel_acceleration>
    <odometry_source>1</odometry_source>
    <publish_odom>true</publish_odom><publish_odom_tf>true</publish_odom_tf>
    <odometry_frame>{name}/odom</odometry_frame>
    <robot_base_frame>{name}/base_link</robot_base_frame><update_rate>35</update_rate>
  </plugin>
</model></sdf>
''')


def make_params(directory, original, name, pose, world_localization=False):
    params = yaml.safe_load(Path(original).read_text())
    base, odom = f'{name}/base_link', f'{name}/odom'
    x, y, yaw = pose
    params['amcl']['ros__parameters'].update(
        base_frame_id=base, odom_frame_id=odom, set_initial_pose=True,
        tf_broadcast=not world_localization,
        initial_pose={'x': x, 'y': y, 'z': 0.0, 'yaw': yaw},
        update_min_d=0.08, update_min_a=0.10, min_particles=350, max_particles=1000,
    )
    params['bt_navigator']['ros__parameters'].update(
        robot_base_frame=base, odom_topic=f'/{name}/odom',
    )
    controller = params['controller_server']['ros__parameters']
    controller['odom_topic'] = f'/{name}/odom'
    controller['progress_checker'].update(required_movement_radius=0.12, movement_time_allowance=12.0)
    controller['general_goal_checker'].update(xy_goal_tolerance=0.15, yaw_goal_tolerance=0.20)
    controller['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 0.58, 'lookahead_dist': 0.48,
        'min_lookahead_dist': 0.32, 'max_lookahead_dist': 0.72,
        'use_velocity_scaled_lookahead_dist': True, 'lookahead_time': 0.85,
        'rotate_to_heading_angular_vel': 1.25, 'rotate_to_heading_min_angle': 0.60,
        'use_rotate_to_heading': True, 'min_approach_linear_velocity': 0.16,
        'approach_velocity_scaling_dist': 0.50, 'max_allowed_time_to_collision_up_to_carrot': 0.85,
        'use_collision_detection': True, 'transform_tolerance': 0.3,
    }
    for key, obstacle in [('local_costmap', 'voxel_layer'), ('global_costmap', 'obstacle_layer')]:
        costmap = params[key][key]['ros__parameters']
        costmap.update(robot_base_frame=base, robot_radius=0.22)
        costmap['inflation_layer'].update(inflation_radius=0.36, cost_scaling_factor=4.0)
        costmap[obstacle]['scan']['topic'] = f'/{name}/scan'
        if key == 'local_costmap':
            costmap['global_frame'] = odom
        else:
            # The traffic scheduler owns inter-robot routing. The local costmap
            # still uses the laser for collision checking along the chosen route.
            costmap['plugins'] = ['static_layer', 'inflation_layer']
    params['behavior_server']['ros__parameters'].update(
        global_frame=odom, robot_base_frame=base,
    )
    params['velocity_smoother']['ros__parameters'].update(
        max_velocity=[0.65, 0.0, 1.6], odom_topic=f'/{name}/odom',
    )
    path = Path(directory) / f'{name}_nav.yaml'
    path.write_text(yaml.safe_dump(params, sort_keys=False))
    return path
