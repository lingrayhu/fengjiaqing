"""Gazebo Classic robot model and Nav2 parameters."""

from pathlib import Path

import yaml

LASER_HEIGHT = 0.165
# Start the simulated rays beyond the chassis footprint (diagonal radius
# 0.22 m) so a body-height scan sees peers without hitting its own model.
LASER_MIN_RANGE = 0.25


def make_robot(directory, name, color, namespaced_tf=True):
    tf_remap = '<remapping>/tf:=tf</remapping>' if namespaced_tf else ''
    wheels = []
    for side, y in (('left', 0.175), ('right', -0.175)):
        geometry = '<geometry><cylinder><radius>0.077</radius><length>0.043</length></cylinder></geometry>'
        wheels.append(f'''<link name="{side}_wheel"><pose>0 {y} 0.077 0 0 0</pose>
          <inertial><mass>0.16</mass><inertia><ixx>0.00027</ixx><iyy>0.00047</iyy>
          <izz>0.00027</izz></inertia></inertial>
          <collision name="tire"><pose>0 0 0 1.570796 0 0</pose>{geometry}
            <surface><friction><ode><mu>1.3</mu><mu2>1.3</mu2></ode></friction></surface>
          </collision>
          <visual name="tire"><pose>0 0 0 1.570796 0 0</pose>{geometry}
            <material><ambient>0.07 0.09 0.12 1</ambient></material></visual></link>
          <joint name="{side}_joint" type="revolute"><parent>base_link</parent>
            <child>{side}_wheel</child><axis><xyz>0 1 0</xyz></axis></joint>''')
    chassis = '<geometry><box><size>0.33 0.29 0.12</size></box></geometry>'
    support = '<geometry><sphere><radius>0.027</radius></sphere></geometry>'
    casters = ''.join(f'''<collision name="caster_{label}">
      <pose>{x} 0 0.027 0 0 0</pose>{support}
      <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>''' for label, x in (('front', 0.135), ('rear', -0.135)))
    (Path(directory) / f'{name}.sdf').write_text(f'''<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}">
  <link name="base_link">
    <inertial><pose>0 0 0.12 0 0 0</pose><mass>2.2</mass>
      <inertia><ixx>0.018</ixx><iyy>0.022</iyy><izz>0.035</izz></inertia></inertial>
    <collision name="chassis"><pose>0 0 0.13 0 0 0</pose>{chassis}</collision>
    {casters}
    <visual name="chassis"><pose>0 0 0.13 0 0 0</pose>{chassis}
      <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
    <visual name="lidar"><pose>0 0 0.217 0 0 0</pose><geometry>
       <cylinder><radius>0.043</radius><length>0.045</length></cylinder></geometry></visual>
    <sensor name="lidar" type="ray"><pose>0 0 {LASER_HEIGHT} 0 0 0</pose><always_on>true</always_on>
      <update_rate>12</update_rate><ray><scan><horizontal><samples>360</samples>
      <min_angle>-3.141593</min_angle><max_angle>3.141593</max_angle></horizontal></scan>
      <range><min>{LASER_MIN_RANGE}</min><max>10.0</max><resolution>0.01</resolution></range></ray>
      <plugin name="{name}_lidar" filename="libgazebo_ros_ray_sensor.so">
        <ros><namespace>/{name}</namespace><remapping>~/out:=scan</remapping></ros>
        <output_type>sensor_msgs/LaserScan</output_type><frame_name>{name}/laser</frame_name>
      </plugin>
    </sensor>
  </link>
  {''.join(wheels)}
  <plugin name="{name}_drive" filename="libgazebo_ros_diff_drive.so">
    <ros><namespace>/{name}</namespace>{tf_remap}</ros>
    <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint>
    <wheel_separation>0.35</wheel_separation><wheel_diameter>0.154</wheel_diameter>
    <max_wheel_torque>5.0</max_wheel_torque><max_wheel_acceleration>3.0</max_wheel_acceleration>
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
        costmap.update(robot_base_frame=base, robot_radius=0.215)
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
