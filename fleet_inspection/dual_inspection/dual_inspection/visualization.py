"""RViz navigation view and inspection overlays."""

import math
from pathlib import Path

import yaml
from PIL import Image
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

from dual_inspection.office import MAP_CENTER, ROBOT_COLORS, ROUTES, STATIONS


BLUE = (0.12, 0.63, 1.0)
GREEN = (0.20, 0.82, 0.48)
GOLD = (1.0, 0.75, 0.18)
INK = (0.12, 0.17, 0.22)


def marker(index, kind, x, y, z, rgb, alpha=1.0):
    item = Marker(id=index, type=kind, action=Marker.ADD)
    item.header.frame_id = 'map'
    item.pose.position = Point(x=x, y=y, z=z)
    item.pose.orientation.w = 1.0
    item.color.r, item.color.g, item.color.b = rgb
    item.color.a = alpha
    return item


def label(index, title, x, y, color=INK, size=0.23):
    item = marker(index, Marker.TEXT_VIEW_FACING, x, y, 0.20, color)
    item.scale.z = size
    item.text = title
    return item


def route_marker(index, route, color):
    item = marker(index, Marker.LINE_STRIP, 0.0, 0.0, 0.10, color, 0.55)
    item.scale.x = 0.045
    item.points = [Point(x=x, y=y, z=0.0) for x, y in ROUTES[route]]
    return item


def target_marker(index, task, color):
    ring = marker(index, Marker.LINE_STRIP, 0.0, 0.0, 0.19, color)
    ring.scale.x = 0.045
    if task is None:
        ring.action = Marker.DELETE
    else:
        x, y, _ = task.pose
        for step in range(25):
            angle = 2 * math.pi * step / 24
            ring.points.append(Point(x=x + 0.34 * math.cos(angle),
                                     y=y + 0.34 * math.sin(angle), z=0.0))
    return ring


def make_markers(robots, status):
    markers = []
    for index, (name, (x, y, _)) in enumerate(STATIONS.items()):
        complete = name in status['completed']
        color = GREEN if complete else GOLD if name == 'E3' else INK
        spot = marker(index, Marker.CYLINDER, x, y, 0.05, color, 0.75)
        spot.scale.x = spot.scale.y = 0.21
        spot.scale.z = 0.05
        markers.extend([spot, label(index + 20, name, x, y - 0.31, INK, 0.20)])

    corridor = status['corridor']
    bypass = next((robot.name for robot in robots if robot.route == 'bypass'), None)
    for index, (route, owner, color) in enumerate((
        ('corridor', corridor, GOLD), ('bypass', bypass, BLUE),
    )):
        markers.append(route_marker(57 + index, route, ROBOT_COLORS.get(owner, color)))
    markers.extend([
        label(52, f"Bypass | {bypass or 'free'}", 14.0, -10.71, INK, 0.20),
        label(53, f"Main aisle | {corridor or 'free'}", 13.4, -6.61, INK, 0.20),
        label(55, f"East return | {status['east_return'] or 'free'}", 20.5, -1.95, INK, 0.23),
    ])

    for index, robot in enumerate(robots):
        color = ROBOT_COLORS[robot.name]
        arrow = marker(70 + index, Marker.ARROW, 0.0, 0.0, 0.18, color)
        arrow.header.frame_id = f'{robot.name}/base_link'
        arrow.frame_locked = True
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.55, 0.20, 0.12

        caption = label(80 + index, f'{robot.name}  {robot.battery.percent:.0f}%', 0.0, 0.34, INK, 0.22)
        caption.header.frame_id = arrow.header.frame_id
        caption.frame_locked = True
        markers.extend([arrow, caption, target_marker(90 + index, robot.task, color)])
        target = status.get('formation_targets', {}).get(robot.name)
        if target:
            target_ring = marker(110 + index, Marker.CYLINDER, *target,
                                 0.07, color, 0.38)
            target_ring.scale.x = target_ring.scale.y = 0.36
            target_ring.scale.z = 0.025
            markers.append(target_ring)
    if status.get('formation_label'):
        markers.append(label(115, status['formation_label'], 15.4, -2.22, BLUE, 0.32))
    return MarkerArray(markers=markers)


def load_office_display_map(map_file):
    metadata = yaml.safe_load(map_file.read_text())
    with Image.open(map_file.parent / metadata['image']) as image:
        grid = image.transpose(Image.FLIP_TOP_BOTTOM)
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.info.width, message.info.height = grid.size
        message.info.resolution = metadata['resolution']
        message.info.origin.position.x, message.info.origin.position.y, _ = metadata['origin']
        message.info.origin.orientation.w = 1.0
        occupancy = {0: 100, 205: -1, 254: 0}
        message.data = [occupancy[pixel] for pixel in grid.getdata()]
    return message


def make_rviz(directory, mapping=False, map_topic='/robot1/map', exploring=False):
    def topic(name, reliability='Reliable', durability='Volatile'):
        return {
            'Value': name, 'Reliability Policy': reliability,
            'Durability Policy': durability, 'History Policy': 'Keep Last',
        }

    displays = [
        {'Class': 'rviz_default_plugins/Map', 'Name': 'Occupancy Map', 'Enabled': True,
         'Alpha': 1.0, 'Color Scheme': 'map', 'Draw Behind': True, 'Use Timestamp': False,
         'Topic': topic('/map' if mapping else map_topic, durability='Transient Local')},
    ]
    for name, rgb in ROBOT_COLORS.items():
        if mapping and name != 'robot1':
            continue
        color = '; '.join(str(round(channel * 255)) for channel in rgb)
        displays.append({
            'Class': 'rviz_common/Group', 'Name': f'/{name}', 'Enabled': True,
            'Displays': [
                {'Class': 'rviz_default_plugins/Path', 'Name': 'Global Plan', 'Enabled': True,
                 'Topic': topic(f'/{name}/plan'), 'Color': color, 'Buffer Length': 1,
                 'Line Style': 'Billboards', 'Line Width': 0.065, 'Alpha': 1.0,
                 'Offset': {'X': 0, 'Y': 0, 'Z': 0.13}, 'Pose Style': 'None'},
                {'Class': 'rviz_default_plugins/LaserScan', 'Name': 'Laser Scan', 'Enabled': True,
                 'Topic': topic(f'/{name}/scan', reliability='Best Effort'),
                 'Color Transformer': 'FlatColor', 'Color': color, 'Decay Time': 0,
                 'Style': 'Points', 'Size (Pixels)': 2, 'Alpha': 0.48},
                {'Class': 'rviz_default_plugins/Polygon', 'Name': 'Robot Footprint', 'Enabled': False,
                 'Topic': topic(f'/{name}/local_costmap/published_footprint'), 'Color': color, 'Alpha': 1.0},
                {'Class': 'rviz_default_plugins/Map', 'Name': 'Local Costmap', 'Enabled': False,
                 'Topic': topic(f'/{name}/local_costmap/costmap', durability='Transient Local'),
                 'Update Topic': topic(f'/{name}/local_costmap/costmap_updates'),
                 'Color Scheme': 'costmap', 'Draw Behind': False, 'Alpha': 0.45},
            ],
        })
    if mapping:
        displays[1]['Displays'] = displays[1]['Displays'][:2] if exploring else [displays[1]['Displays'][1]]
        displays.append({'Class': 'rviz_default_plugins/TF', 'Name': 'Robot TF', 'Enabled': True,
                         'Frame Timeout': 10.0, 'Show Arrows': False, 'Show Names': False,
                         'Marker Scale': 0.65})
        if exploring:
            displays.append({'Class': 'rviz_default_plugins/Pose', 'Name': 'Exploration Target',
                             'Enabled': True, 'Shape': 'Arrow', 'Color': '255; 140; 0',
                             'Topic': topic('/exploration/target', durability='Transient Local')})
    else:
        displays.extend([
            {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Fleet Poses and Goals',
             'Enabled': True, 'Topic': topic('/inspection/markers')},
            {'Class': 'rviz_default_plugins/TF', 'Name': 'TF', 'Enabled': False},
        ])
    config = {
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
        'Visualization Manager': {
            'Class': '', 'Enabled': True, 'Displays': displays,
            'Global Options': {'Fixed Frame': 'map', 'Background Color': '176; 181; 187', 'Frame Rate': 30},
            'Tools': [{'Class': f'rviz_default_plugins/{tool}'}
                      for tool in ('MoveCamera', 'Select', 'FocusCamera', 'Measure')],
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho',
                                  'Scale': 33, 'X': MAP_CENTER[0], 'Y': MAP_CENTER[1], 'Angle': 0.0}},
        },
        'Window Geometry': {'Width': 1250, 'Height': 760},
    }
    (Path(directory) / 'inspection.rviz').write_text(yaml.safe_dump(config, sort_keys=False))
