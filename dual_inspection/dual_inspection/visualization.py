"""Inspection labels, robot tracks and the RViz view."""

from pathlib import Path

import yaml
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from dual_inspection.office import BAYS, HOMES, MAP_CENTER, ROUTES, STATIONS


BLUE = (0.12, 0.63, 1.0)
ORANGE = (1.0, 0.48, 0.18)
GREEN = (0.20, 0.82, 0.48)
GOLD = (1.0, 0.75, 0.18)
WHITE = (0.93, 0.95, 0.98)


def marker(index, kind, x, y, z, rgb, alpha=1.0):
    item = Marker(id=index, type=kind, action=Marker.ADD)
    item.header.frame_id = 'map'
    item.pose.position = Point(x=x, y=y, z=z)
    item.pose.orientation.w = 1.0
    item.color.r, item.color.g, item.color.b = rgb
    item.color.a = alpha
    return item


def label(index, title, x, y, color=WHITE, size=0.23):
    item = marker(index, Marker.TEXT_VIEW_FACING, x, y, 0.20, color)
    item.scale.z = size
    item.text = title
    return item


def route_marker(index, route, color):
    item = marker(index, Marker.LINE_STRIP, 0.0, 0.0, 0.12, color, 0.8)
    item.scale.x = 0.10
    item.points = [Point(x=x, y=y, z=0.0) for x, y in ROUTES[route]]
    return item


def make_markers(robots, status):
    markers = []
    for index, (name, (x, y, _)) in enumerate(STATIONS.items()):
        complete = name in status['completed']
        color = GREEN if complete else GOLD if name == 'E3' else WHITE
        spot = marker(index, Marker.CYLINDER, x, y, 0.05, color, 0.65)
        spot.scale.x = spot.scale.y = 0.38
        spot.scale.z = 0.06
        markers += [spot, label(index + 20, name + ('  DONE' if complete else ''), x, y - 0.32, color)]
    for side_index, bays in enumerate(BAYS.values()):
        for robot_index, (x, y, _) in enumerate(bays.values()):
            index = 40 + 2 * side_index + robot_index
            color = BLUE if robot_index == 0 else ORANGE
            markers.append(label(index, f'BAY {robot_index + 1}', x, y, color, 0.16))
    corridor = status['corridor']
    bypass = next((robot.name for robot in robots if robot.route == 'bypass'), None)
    markers += [
        route_marker(57, 'corridor', GOLD if corridor else WHITE),
        route_marker(58, 'bypass', BLUE),
        label(52, 'SOUTH BYPASS: ' + (bypass or 'FREE'), 14.0, -10.69, BLUE, 0.20),
        label(53, 'MAIN AISLE: ' + (corridor or 'FREE'), 13.4, -6.60, GOLD, 0.20),
        label(54, 'WEST INSPECTION', 5.8, -2.05, WHITE, 0.23),
        label(55, 'EAST EQUIPMENT', 21.3, -2.23, WHITE, 0.23),
        label(56, 'MISSION COMPLETE' if status['finished'] else 'MISSION STOPPED' if status['stopped']
              else 'DUAL ROBOT INSPECTION  /  ' + status['policy'].upper(), 12.7, 0.25, WHITE, 0.27),
    ]
    for index, (robot, color) in enumerate(zip(robots, (BLUE, ORANGE))):
        x, y = robot.position or HOMES[robot.name][:2]
        trail = marker(70 + index, Marker.LINE_STRIP, 0.0, 0.0, 0.09, color, 0.78)
        trail.scale.x = 0.04
        trail.points = [Point(x=px, y=py, z=0.0) for px, py in robot.trail]
        dot = marker(72 + index, Marker.CYLINDER, x, y, 0.14, color)
        dot.scale.x = dot.scale.y = 0.33
        dot.scale.z = 0.12
        task = robot.task.station if robot.task else ''
        phase = robot.phase.replace('_', ' ').upper()
        markers += [trail, dot, label(74 + index, robot.name.upper(), x, y + 0.29, color, 0.17),
                    label(76 + index, f'{robot.name.upper()}  {phase}  {task}',
                          6.0 if index == 0 else 19.4, -14.30, color, 0.21)]
    return MarkerArray(markers=markers)


def make_rviz(directory):
    def topic(name):
        return {'Value': name, 'Reliability Policy': 'Reliable', 'History Policy': 'Keep Last'}

    displays = [
        {'Class': 'rviz_default_plugins/Map', 'Name': 'Floor plan', 'Enabled': True,
         'Alpha': 0.50, 'Color Scheme': 'map', 'Topic': {
             **topic('/robot1/map'), 'Durability Policy': 'Transient Local',
         }},
        {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Inspection status',
         'Enabled': True, 'Topic': topic('/inspection/markers')},
    ]
    for name, color in [('robot1', '40; 151; 255'), ('robot2', '255; 124; 42')]:
        displays.append({'Class': 'rviz_default_plugins/Path', 'Name': name + ' Nav2 plan',
                         'Enabled': True, 'Topic': topic(f'/{name}/plan'), 'Color': color,
                         'Line Style': 'Billboards', 'Line Width': 0.04, 'Alpha': 0.85})
    config = {
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
        'Visualization Manager': {
            'Class': '', 'Enabled': True, 'Displays': displays,
            'Global Options': {'Fixed Frame': 'map', 'Background Color': '32; 40; 53', 'Frame Rate': 30},
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho',
                                  'Scale': 39, 'X': MAP_CENTER[0], 'Y': MAP_CENTER[1], 'Angle': 0.0}},
        },
        'Window Geometry': {'Width': 1250, 'Height': 760},
    }
    (Path(directory) / 'inspection.rviz').write_text(yaml.safe_dump(config, sort_keys=False))
