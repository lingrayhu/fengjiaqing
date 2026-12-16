"""Generate a Gazebo Classic world and Nav2 grid from the Open-RMF Office L1 map."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw
import yaml


OFFICE_SOURCE = Path('rmf_demos_maps/maps/office/office.building.yaml')
MAP_CENTER = (12.7, -7.05)

# These goals are based on the Office named waypoints and lane coordinates in metres.
HOMES = {'robot1': (10.43, -5.58, -math.pi / 2), 'robot2': (20.42, -5.31, math.pi / 2)}
STATIONS = {
    'W1': (10.09, -6.98, math.pi),
    'W2': (10.25, -3.09, 0.0),
    'W3': (8.03, -10.77, math.pi),
    'E1': (20.64, -3.99, math.pi / 2),
    'E2': (16.85, -5.40, math.pi / 2),
    'E3': (20.86, -7.63, 0.0),
}
BAYS = {
    'W': {'robot1': (10.10, -6.37, 0.0), 'robot2': (9.62, -7.46, 0.0)},
    'E': {'robot1': (17.52, -6.93, math.pi), 'robot2': (17.15, -6.60, math.pi)},
}
ROUTES = {
    'corridor': ((10.80, -6.98), (16.50, -6.98)),
    'bypass': ((9.30, -11.13), (18.75, -11.13)),
}

# Primitive footprints for the upstream furniture positions (width, depth, height).
FURNITURE = {
    'OfficeChair': ((0.37, 0.38, 0.63), '0.18 0.32 0.44 1'),
    'AdjTable': ((0.46, 0.83, 0.70), '0.63 0.47 0.32 1'),
    'SmallCubicle': ((0.59, 0.58, 0.72), '0.56 0.64 0.69 1'),
    'BigCubicle': ((0.65, 0.68, 0.82), '0.48 0.57 0.63 1'),
    'Cabinet': ((0.63, 0.43, 0.82), '0.64 0.69 0.68 1'),
    'Fridge': ((0.58, 0.56, 1.03), '0.78 0.82 0.84 1'),
    'Drawer': ((0.38, 0.46, 0.55), '0.59 0.60 0.62 1'),
    'SquareShelf': ((0.63, 0.28, 0.76), '0.56 0.43 0.33 1'),
    'ConfTable': ((1.64, 0.61, 0.72), '0.51 0.36 0.25 1'),
    'CoffeeTable': ((0.45, 0.60, 0.51), '0.57 0.40 0.30 1'),
    'TrashBin': ((0.18, 0.18, 0.41), '0.26 0.42 0.44 1'),
}


def crossing_segment(side, route):
    points = ROUTES[route]
    return points if side == 'W' else points[::-1]


def inside_corridor(position):
    (west_x, y), (east_x, _) = ROUTES['corridor']
    return west_x + 0.25 < position[0] < east_x - 0.25 and abs(position[1] - y) < 0.45


def box(world, name, x, y, z, size, color, yaw=0.0, collision=True):
    geometry = f'<geometry><box><size>{" ".join(map(str, size))}</size></box></geometry>'
    collider = f'<collision name="collision">{geometry}</collision>' if collision else ''
    world.append(ET.fromstring(f'''<model name="{name}"><static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose><link name="body">{collider}
      <visual name="visual">{geometry}<material><ambient>{color}</ambient>
      <diffuse>{color}</diffuse></material></visual></link></model>'''))


def rectangle(x, y, width, depth, yaw):
    cos, sin = math.cos(yaw), math.sin(yaw)
    return [
        (x + u * cos - v * sin, y + u * sin + v * cos)
        for u, v in [(-width/2, -depth/2), (width/2, -depth/2),
                     (width/2, depth/2), (-width/2, depth/2)]
    ]


def make_world(directory, repository):
    directory = Path(directory)
    source = Path(repository).expanduser() / OFFICE_SOURCE
    if not source.is_file():
        raise FileNotFoundError(f'{source} is missing. Set map_repo:= to the rmf_demos checkout.')
    building = yaml.safe_load(source.read_text())
    level = building['levels']['L1']
    raw = level['vertices']
    scales = [options['distance'][1] / math.dist(raw[a][:2], raw[b][:2])
              for a, b, options in level['measurements']]
    scale = sum(scales) / len(scales)
    vertices = [(x * scale, -y * scale) for x, y, *_ in raw]
    gx, gy = MAP_CENTER
    root = ET.fromstring(f'''<sdf version="1.6"><world name="open_rmf_office">
      <scene><ambient>0.65 0.65 0.65 1</ambient><background>0.10 0.15 0.21 1</background>
        <shadows>false</shadows></scene>
      <gui><camera name="overview"><pose>{gx} {gy} 26.5 0 1.570796 0</pose>
        <view_controller>orbit</view_controller></camera></gui>
      <physics type="ode"><max_step_size>0.004</max_step_size>
        <real_time_update_rate>250</real_time_update_rate></physics>
      <light name="sun" type="directional"><diffuse>0.86 0.86 0.86 1</diffuse>
        <direction>-0.2 0.2 -1</direction></light>
    </world></sdf>''')
    world = root.find('world')
    box(world, 'floor', gx, gy, -0.03, (28, 16, 0.06), '0.27 0.33 0.38 1')

    resolution, ox, oy = 0.04, 0.0, -14.3
    width, height = 650, 365
    grid = Image.new('L', (width, height), 0)
    painter = ImageDraw.Draw(grid)

    def paint(points, value):
        painter.polygon([(round((x - ox) / resolution), height - 1 - round((y - oy) / resolution))
                         for x, y in points], fill=value)

    for floor in level['floors']:
        paint([vertices[index] for index in floor['vertices']], 254)
    for index, (a, b, _) in enumerate(level['walls']):
        (x0, y0), (x1, y1) = vertices[a], vertices[b]
        x, y = (x0 + x1) / 2, (y0 + y1) / 2
        yaw = math.atan2(y1 - y0, x1 - x0)
        length = math.dist(vertices[a], vertices[b]) + 0.10
        box(world, f'wall_{index}', x, y, 0.47, (length, 0.12, 0.94),
            '0.79 0.82 0.79 1', yaw)
        paint(rectangle(x, y, length, 0.12, yaw), 0)

    for index, item in enumerate(level['models']):
        family = next((name for name in FURNITURE if name in item['model_name']), None)
        if family is None or not item['static']:
            continue
        size, color = FURNITURE[family]
        x, y, yaw = item['x'] * scale, -item['y'] * scale, item['yaw']
        box(world, f'furniture_{index}_{family}', x, y, size[2] / 2, size, color, yaw)
        paint(rectangle(x, y, *size[:2], yaw), 0)

    for route, ((x0, y), (x1, _)) in ROUTES.items():
        color = '0.95 0.65 0.15 1' if route == 'corridor' else '0.15 0.54 0.96 1'
        box(world, route, (x0 + x1) / 2, y, 0.008, (x1 - x0, 0.16, 0.004), color, collision=False)
        for index, x in enumerate((x0, x1)):
            box(world, f'{route}_gate_{index}', x, y, 0.008, (0.14, 0.55, 0.004), color, collision=False)
    for name, (x, y, _) in {**STATIONS, **HOMES}.items():
        color = '0.98 0.24 0.16 1' if name == 'E3' else '0.16 0.77 0.54 1'
        if name in HOMES:
            color = '0.63 0.74 0.88 1'
        box(world, f'mark_{name}', x, y, 0.008, (0.48, 0.48, 0.004), color, collision=False)

    ET.ElementTree(root).write(directory / 'lab.world', encoding='utf-8', xml_declaration=True)
    grid.save(directory / 'lab.pgm')
    (directory / 'lab.yaml').write_text(yaml.safe_dump({
        'image': 'lab.pgm', 'resolution': resolution, 'origin': [ox, oy, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
    }))
