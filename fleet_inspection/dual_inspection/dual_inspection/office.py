"""Generate a Gazebo Classic world and Nav2 grid from the Open-RMF Office L1 map."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw
import yaml


OFFICE_SOURCE = Path('rmf_demos_maps/maps/office/office.building.yaml')
OFFICE_BOUNDS = (7.0, -12.08, 23.8, -1.80)
MAP_CENTER = (
    (OFFICE_BOUNDS[0] + OFFICE_BOUNDS[2]) / 2,
    (OFFICE_BOUNDS[1] + OFFICE_BOUNDS[3]) / 2,
)

# These goals are based on the Office named waypoints and lane coordinates in metres.
HOMES = {
    'robot1': (10.43, -5.58, -math.pi / 2),
    'robot2': (20.42, -5.31, math.pi / 2),
    'robot3': (21.60, -8.40, math.pi),
}
HOME_SIDES = {'robot1': 'W', 'robot2': 'E', 'robot3': 'E'}
ROBOT_COLORS = {
    'robot1': (0.13, 0.63, 0.97),
    'robot2': (1.0, 0.52, 0.24),
    'robot3': (0.72, 0.55, 0.99),
}
STATIONS = {
    'W1': (10.09, -6.98, math.pi),
    'W2': (10.25, -3.09, 0.0),
    'W3': (8.03, -10.77, math.pi),
    'W4': (9.15, -5.60, math.pi / 2),
    'E1': (20.64, -3.99, math.pi / 2),
    'E2': (16.85, -5.40, math.pi / 2),
    'E3': (20.86, -7.63, 0.0),
    'E4': (21.03, -9.47, -math.pi / 2),
    'E5': (20.74, -10.43, -math.pi / 2),
}
BAYS = {
    'W': {'robot1': (10.10, -6.37, 0.0), 'robot2': (9.62, -7.22, 0.0), 'robot3': (9.55, -6.22, 0.0)},
    'E': {'robot1': (17.52, -6.93, math.pi), 'robot2': (17.15, -6.60, math.pi), 'robot3': (18.40, -7.0, math.pi)},
}
# The two eastbound returns diverge into different rooms after the shared approach.
EAST_RETURN_CLEARANCE = {
    'robot2': (19.75, -6.0, 1),
    'robot3': (20.00, -7.80, -1),
}
ROUTES = {
    'corridor': ((10.80, -6.98), (16.50, -6.98)),
    'bypass': ((9.30, -11.13), (18.75, -11.13)),
}

# Footprints of the simplified models in the source Office layout.
FURNITURE_FOOTPRINTS = {
    'OfficeChair': (0.37, 0.38),
    'AdjTable': (0.46, 0.83),
    'SmallCubicle': (0.59, 0.58),
    'BigCubicle': (0.65, 0.68),
    'Cabinet': (0.63, 0.43),
    'Fridge': (0.58, 0.56),
    'Drawer': (0.38, 0.46),
    'SquareShelf': (0.63, 0.28),
    'ConfTable': (1.64, 0.61),
    'CoffeeTable': (0.45, 0.6),
}
FURNITURE_HEIGHT = 0.55
# Bounds of the central workstations and partitions, between the two routes.
WORKSTATION_BOUNDS = (8.66, -10.71, 18.18, -7.74)

# Groups refer to positions in Office L1's models list. Keep separate groups
# on opposite sides of an aisle or room entrance.
PERIMETER_GROUPS = {
    'west_meeting_area': ((0, 1, 2, 3, 4, 5, 6, 7, 51), 1.10),
    'west_room_storage': ((72, 73), 1.10),
    'west_entry_table': ((11,), 1.10),
    'west_middle_table': ((30,), 4.2286),
    'west_entry_drawer': ((64,), 1.18),
    'west_south_furniture': ((21, 22, 74), 1.10),
    'pantry_desks': ((9, 10, 12, 31, 48), 0.0),
    'pantry_fridges': ((8, 61), 0.0),
    'pantry_storage': ((69, 70), 0.0),
    'north_cabinet': ((52,), 0.0),
    'northeast_tables': ((32, 63, 71), 0.03),
    'northeast_furniture': ((33, 62, 65), 1.40),
    'northeast_shelf': ((60,), 0.0),
    'east_entry_desk': ((29,), 0.0),
    'east_entry_cabinets': ((75, 76), 0.0),
    'east_upper_desk': ((28, 35), 0.0),
    'east_lower_furniture': ((27, 36, 50), 0.0),
    'east_drawers': ((77, 78), 0.0),
}


# Office L1 interior partitions. The exterior is built separately so its
# former alcoves, angled edges and entrances do not survive inside the rectangle.
INTERIOR_WALLS = {
    (6, 7), (7, 12), (12, 11), (7, 8), (8, 9), (9, 10),
    (15, 16), (16, 17), (18, 19), (70, 71), (71, 72),
}
OMITTED_FURNITURE = {
    'west_meeting_area', 'west_room_storage', 'west_middle_table',
    'northeast_furniture', 'northeast_tables', 'pantry_fridges',
    'west_south_furniture', 'east_lower_furniture', 'east_entry_cabinets',
}


# Offset the east desk to retain clearance within the original work area.
EAST_WALL_OFFSETS = {'east_upper_desk': (-0.04, 0.0)}


def crossing_segment(side, route):
    points = ROUTES[route]
    return points if side == 'W' else points[::-1]


def inside_corridor(position):
    (west_x, y), (east_x, _) = ROUTES['corridor']
    return west_x + 0.25 < position[0] < east_x - 0.25 and abs(position[1] - y) < 0.45


def box(world, name, x, y, z, size, color, yaw=0.0, collision=True, visual=True, extra=''):
    geometry = f'<geometry><box><size>{" ".join(map(str, size))}</size></box></geometry>'
    collider = f'<collision name="collision">{geometry}</collision>' if collision else ''
    body = f'<visual name="visual">{geometry}{_material(color)}</visual>' if visual else ''
    world.append(ET.fromstring(f'''<model name="{name}"><static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose><link name="body">{collider}{body}{extra}</link></model>'''))


def _material(color):
    return f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'


def _box_part(name, pose, size, color, collision=False):
    x, y, z, roll, pitch, yaw = pose
    geometry = f'<geometry><box><size>{" ".join(map(str, size))}</size></box></geometry>'
    xml = (f'<visual name="v_{name}"><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>'
           f'{geometry}{_material(color)}</visual>')
    if collision:
        xml += (f'<collision name="c_{name}"><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>'
                f'{geometry}</collision>')
    return xml


def _cylinder_part(name, pose, radius, length, color, collision=False):
    x, y, z, roll, pitch, yaw = pose
    geometry = (f'<geometry><cylinder><radius>{radius}</radius>'
                f'<length>{length}</length></cylinder></geometry>')
    xml = (f'<visual name="v_{name}"><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>'
           f'{geometry}{_material(color)}</visual>')
    if collision:
        xml += (f'<collision name="c_{name}"><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>'
                f'{geometry}</collision>')
    return xml


def _sphere_part(name, pose, radius, color, collision=False):
    x, y, z, roll, pitch, yaw = pose
    geometry = f'<geometry><sphere><radius>{radius}</radius></sphere></geometry>'
    xml = (f'<visual name="v_{name}"><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>'
           f'{geometry}{_material(color)}</visual>')
    if collision:
        xml += (f'<collision name="c_{name}"><pose>{x} {y} {z} {roll} {pitch} {yaw}</pose>'
                f'{geometry}</collision>')
    return xml


def _mesh_part(name, mesh_file, x, y, z, center_xy, yaw=0.0, scale=(1.0, 1.0, 1.0)):
    """Place a textured Collada mesh with its raw XY center at local (x, y)."""
    cx, cy = center_xy
    sx, sy, sz = scale
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    rx = cx * sx * cos_y - cy * sy * sin_y
    ry = cx * sx * sin_y + cy * sy * cos_y
    tx, ty = x - rx, y - ry
    return (f'<visual name="v_{name}"><pose>{tx} {ty} {z} 0 0 {yaw}</pose>'
            f'<geometry><mesh><uri>model://office_props/meshes/{mesh_file}</uri>'
            f'<scale>{sx} {sy} {sz}</scale></mesh></geometry></visual>')


def _model(world, name, x, y, yaw, body):
    world.append(ET.fromstring(f'''<model name="{name}"><static>true</static>
      <pose>{x} {y} 0 0 0 {yaw}</pose><link name="body">{body}</link></model>'''))


def _monitor(prefix, x, y, top_z, width, yaw=0.0):
    """Detailed monitor standing on a desk whose top surface is at top_z."""
    return ''.join([
        _box_part(f'{prefix}_base', (x, y, top_z + 0.008, 0, 0, yaw),
                  (width * 0.44, 0.16, 0.016), '0.16 0.17 0.19 1'),
        _cylinder_part(f'{prefix}_neck', (x, y - 0.04, top_z + 0.09, 0, 0, 0),
                       0.020, 0.16, METAL),
        _box_part(f'{prefix}_frame', (x, y - 0.06, top_z + 0.27, 0.22, 0, yaw),
                  (width, 0.035, 0.34), '0.075 0.082 0.10 1'),
        _box_part(f'{prefix}_screen', (x, y - 0.038, top_z + 0.27, 0.22, 0, yaw),
                  (width - 0.055, 0.012, 0.285), '0.14 0.33 0.46 1'),
        _box_part(f'{prefix}_window', (x - width * 0.16, y - 0.030, top_z + 0.29, 0.22, 0, yaw),
                  (width * 0.42, 0.008, 0.17), '0.72 0.82 0.88 1'),
        _box_part(f'{prefix}_bar', (x + width * 0.24, y - 0.030, top_z + 0.21, 0.22, 0, yaw),
                  (width * 0.26, 0.008, 0.055), '0.24 0.56 0.68 1'),
        _box_part(f'{prefix}_led', (x, y - 0.042, top_z + 0.105, 0.22, 0, yaw),
                  (0.025, 0.008, 0.012), '0.30 0.82 0.95 1'),
    ])


def _keyboard(prefix, x, y, top_z, width=0.42):
    parts = [_box_part(f'{prefix}_base', (x, y, top_z + 0.008, 0, 0, 0),
                       (width, 0.155, 0.016), '0.15 0.16 0.18 1')]
    for row in range(3):
        for col in range(9):
            key_x = x - width * 0.40 + col * width * 0.10
            key_y = y - 0.045 + row * 0.032
            shade = '0.26 0.29 0.32 1' if (row + col) % 4 == 0 else '0.065 0.075 0.095 1'
            parts.append(_box_part(f'{prefix}_key_{row}_{col}', (key_x, key_y, top_z + 0.019, 0, 0, 0),
                                   (width * 0.065, 0.024, 0.010), shade))
    parts.append(_box_part(f'{prefix}_space', (x + width * 0.02, y - 0.062, top_z + 0.019, 0, 0, 0),
                           (width * 0.40, 0.021, 0.010), '0.065 0.075 0.095 1'))
    return ''.join(parts)


def _wall_details(length):
    """Baseboard, top trim and panel seams for a wall model at z = 0.47."""
    parts = [
        _box_part('baseboard', (0, 0, -0.42, 0, 0, 0), (length, 0.145, 0.10), '0.36 0.38 0.38 1'),
        _box_part('top_trim', (0, 0, 0.4525, 0, 0, 0), (length, 0.135, 0.035), '0.70 0.73 0.71 1'),
        _box_part('lower_band', (0, 0, -0.20, 0, 0, 0), (length, 0.123, 0.34), '0.69 0.73 0.72 1'),
    ]
    count = max(1, int(round(length / 0.95)))
    for i in range(1, count):
        x = -length / 2 + i * length / count
        parts.append(_box_part(f'seam_{i}', (x, 0, 0.10, 0, 0, 0),
                               (0.012, 0.123, 0.58), '0.66 0.69 0.68 1'))
    return ''.join(parts)


def rectangle(x, y, width, depth, yaw):
    cos, sin = math.cos(yaw), math.sin(yaw)
    return [
        (x + u * cos - v * sin, y + u * sin + v * cos)
        for u, v in [(-width/2, -depth/2), (width/2, -depth/2),
                     (width/2, depth/2), (-width/2, depth/2)]
    ]


METAL = '0.24 0.27 0.30 1'
BLACK = '0.06 0.07 0.09 1'
WHITE = '0.92 0.93 0.94 1'
FABRIC_BLUE = '0.17 0.30 0.46 1'
FABRIC_GREY = '0.34 0.37 0.41 1'
FABRIC_GREEN = '0.20 0.42 0.35 1'


def _desk_parts(variant=0):
    fabric = (FABRIC_BLUE, FABRIC_GREY, FABRIC_GREEN)[variant % 3]
    parts = [
        _mesh_part('desk', 'table.dae', 0.0, 0.0, 0.0, center_xy=(0.25, 0.6), yaw=math.pi / 2),
        _box_part('divider', (0, -0.27, 0.94, 0, 0, 0), (1.16, 0.035, 0.28), '0.40 0.45 0.50 1'),
        _box_part('divider_trim', (0, -0.27, 0.805, 0, 0, 0), (1.18, 0.045, 0.025), METAL),
        _box_part('pc_tower', (0.45, 0.02, 0.31, 0, 0, 0), (0.18, 0.40, 0.58), '0.11 0.12 0.14 1'),
        _box_part('pc_front', (0.45, 0.225, 0.31, 0, 0, 0), (0.15, 0.02, 0.52), '0.18 0.19 0.21 1'),
        _box_part('pc_led', (0.42, 0.238, 0.52, 0, 0, 0), (0.025, 0.012, 0.025), '0.25 0.78 0.92 1'),
    ]
    if variant % 3 == 1:
        parts.append(_monitor('monitor_0', -0.27, -0.12, 0.775, 0.44))
        parts.append(_monitor('monitor_1', 0.27, -0.12, 0.775, 0.44))
    else:
        parts.append(_monitor('monitor_0', 0.0, -0.12, 0.775, 0.56))
    parts.append(_keyboard('kb', 0.02, 0.06, 0.775, 0.40))
    parts.append(_box_part('mouse_base', (0.30, 0.05, 0.783, 0, 0, 0),
                           (0.055, 0.095, 0.018), '0.15 0.16 0.18 1'))
    parts.append(_sphere_part('mouse_top', (0.30, 0.05, 0.799, 0, 0, 0),
                              0.034, '0.20 0.22 0.25 1'))
    parts.append(_box_part('notebook', (-0.43, 0.06, 0.783, 0, 0, 0.12),
                           (0.18, 0.25, 0.016), WHITE))
    parts.append(_box_part('notebook_cover', (-0.43, 0.06, 0.793, 0, 0, 0.12),
                           (0.18, 0.25, 0.004), '0.30 0.42 0.55 1'))
    parts.append(_cylinder_part('mug', (0.44, -0.10, 0.825, 0, 0, 0),
                                0.042, 0.10, '0.88 0.87 0.82 1'))
    parts.append(_box_part('sticky_yellow', (-0.50, -0.14, 0.783, 0, 0, 0.10),
                           (0.075, 0.075, 0.006), '0.95 0.84 0.28 1'))
    parts.append(_box_part('sticky_pink', (-0.50, -0.05, 0.783, 0, 0, -0.06),
                           (0.075, 0.075, 0.006), '0.93 0.52 0.62 1'))
    if variant % 2 == 0:
        parts.append(_cylinder_part('lamp_base', (0.48, -0.16, 0.788, 0, 0, 0),
                                    0.07, 0.025, '0.18 0.19 0.21 1'))
        parts.append(_cylinder_part('lamp_arm', (0.48, -0.16, 0.97, 0.15, 0.25, 0),
                                    0.013, 0.36, METAL))
        parts.append(_cylinder_part('lamp_shade', (0.40, -0.08, 1.14, 0.5, 0.4, 0),
                                    0.08, 0.09, '0.24 0.26 0.29 1'))
        parts.append(_sphere_part('lamp_bulb', (0.40, -0.08, 1.10, 0, 0, 0),
                                  0.034, '0.98 0.92 0.70 1'))
    parts.append(_mesh_part('chair_mesh', 'chair.dae', 0.0, 0.86, 0.0,
                            center_xy=(0.24, 0.225), yaw=-math.pi / 2))
    parts.append(_box_part('chair_cushion', (0.0, 0.86, 0.505, 0, 0, -math.pi / 2),
                           (0.39, 0.37, 0.045), fabric))
    return parts


def _central_workstations(world):
    left, bottom, right, top = WORKSTATION_BOUNDS
    cx, cy = (left + right) / 2, (bottom + top) / 2
    pitch = 1.32
    for row, (dy, yaw) in enumerate(((0.31, 0.0), (-0.31, math.pi))):
        for col in range(7):
            x = cx - 3 * pitch + col * pitch
            y = cy + dy
            _model(world, f'workstation_{row}_{col}', x, y, yaw,
                   ''.join(_desk_parts(row * 7 + col)))


def _item_parts(family, variant=0):
    """Detailed visuals fitted inside a furniture item's original footprint."""
    if family == 'OfficeChair':
        return ''.join([
            _mesh_part('chair', 'chair.dae', 0.0, 0.0, 0.0, center_xy=(0.24, 0.225),
                       yaw=math.pi / 2, scale=(0.37 / 0.48, 0.38 / 0.45, 0.95)),
            _box_part('cushion', (0.0, 0.0, 0.45, 0, 0, 0), (0.33, 0.33, 0.045), FABRIC_GREY),
        ])
    if family == 'AdjTable':
        w, d = FURNITURE_FOOTPRINTS['AdjTable']
        top = 0.78 * 0.96
        return ''.join([
            _mesh_part('desk', 'table.dae', 0.0, 0.0, 0.0, center_xy=(0.25, 0.6),
                       scale=(w / 0.5, d / 1.2, 0.96)),
            _monitor('monitor', 0.0, -d * 0.22, top - 0.005, min(0.42, w * 0.85)),
            _keyboard('kb', 0.0, d * 0.10, top - 0.005, min(0.34, w * 0.72)),
            _cylinder_part('mug', (w * 0.30, -d * 0.30, top + 0.05, 0, 0, 0),
                           0.038, 0.095, '0.88 0.87 0.82 1'),
            _box_part('papers', (-w * 0.28, d * 0.24, top + 0.006, 0, 0, 0.15),
                      (0.16, 0.21, 0.012), WHITE),
        ])
    if family in ('SmallCubicle', 'BigCubicle'):
        w, d = FURNITURE_FOOTPRINTS[family]
        top = 0.78 * 0.95
        return ''.join([
            _mesh_part('desk', 'table.dae', 0.0, 0.0, 0.0, center_xy=(0.25, 0.6),
                       scale=(w / 0.5, d / 1.2, 0.95)),
            _box_part('divider', (0, -d / 2 + 0.02, 0.93, 0, 0, 0),
                      (w * 0.94, 0.035, 0.30), '0.40 0.45 0.50 1'),
            _box_part('divider_trim', (0, -d / 2 + 0.02, 0.775, 0, 0, 0),
                      (w * 0.96, 0.045, 0.025), METAL),
            _monitor('monitor', 0.0, -d * 0.20, top - 0.005, min(0.46, w * 0.78)),
            _keyboard('kb', 0.0, d * 0.08, top - 0.005, min(0.36, w * 0.64)),
            _box_part('pc_tower', (w * 0.32, d * 0.05, 0.30, 0, 0, 0),
                      (0.16, 0.36, 0.56), '0.11 0.12 0.14 1'),
            _box_part('pc_front', (w * 0.32, d * 0.05 + 0.185, 0.30, 0, 0, 0),
                      (0.13, 0.018, 0.50), '0.18 0.19 0.21 1'),
        ])
    if family == 'Cabinet':
        w, d = FURNITURE_FOOTPRINTS['Cabinet']
        return ''.join([
            _mesh_part('cabinet', 'cupboard.dae', 0.0, 0.0, 0.0, center_xy=(0.175, 0.252),
                       scale=(w / 0.35, d / 0.5, 2.0)),
            _box_part('top_box', (-w * 0.18, 0.0, 1.035, 0, 0, 0),
                      (0.16, 0.20, 0.06), '0.78 0.80 0.78 1'),
        ])
    if family == 'Drawer':
        w, d = FURNITURE_FOOTPRINTS['Drawer']
        return ''.join([
            _mesh_part('drawer', 'cupboard.dae', 0.0, 0.0, 0.0, center_xy=(0.175, 0.252),
                       scale=(w / 0.35, d / 0.5, 1.35)),
            _box_part('tray', (0.0, 0.0, 0.695, 0, 0, 0), (0.24, 0.30, 0.03), '0.30 0.33 0.36 1'),
            _box_part('papers', (0.02, 0.02, 0.722, 0, 0, 0.10), (0.20, 0.26, 0.025), WHITE),
        ])
    if family == 'SquareShelf':
        w, d = FURNITURE_FOOTPRINTS['SquareShelf']
        return ''.join([
            _mesh_part('shelf', 'bookshelft.dae', 0.0, 0.0, 0.0, center_xy=(0.205, 0.0),
                       yaw=-math.pi / 2, scale=(d / 0.41, w / 1.2, 0.85)),
        ])
    if family == 'ConfTable':
        w, d = FURNITURE_FOOTPRINTS['ConfTable']
        top = 0.78 * 0.96
        return ''.join([
            _mesh_part('table', 'table.dae', 0.0, 0.0, 0.0, center_xy=(0.25, 0.6),
                       yaw=math.pi / 2, scale=(d / 0.5, w / 1.2, 0.96)),
            _box_part('phone', (0.0, 0.0, top + 0.025, 0, 0, 0), (0.24, 0.20, 0.045), '0.12 0.13 0.15 1'),
            _box_part('papers', (-w * 0.26, -d * 0.12, top + 0.008, 0, 0, 0.12), (0.26, 0.19, 0.012), WHITE),
        ])
    if family == 'CoffeeTable':
        w, d = FURNITURE_FOOTPRINTS['CoffeeTable']
        return ''.join([
            _mesh_part('tea_table', 'tea_table.dae', 0.0, 0.0, 0.0, center_xy=(0.35, 0.703),
                       scale=(w / 0.7, d / 1.4, 0.9)),
        ])
    if family == 'Fridge':
        w, d = FURNITURE_FOOTPRINTS['Fridge']
        return ''.join([
            _box_part('fridge_body', (0, 0, 0.875, 0, 0, 0), (w * 0.94, d * 0.92, 1.75), '0.72 0.74 0.76 1'),
            _box_part('fridge_lower', (0, d * 0.47, 0.36, 0, 0, 0), (w * 0.88, 0.03, 0.62), '0.80 0.82 0.84 1'),
            _box_part('fridge_upper', (0, d * 0.47, 1.16, 0, 0, 0), (w * 0.88, 0.03, 0.96), '0.80 0.82 0.84 1'),
            _box_part('handle_upper', (-w * 0.36, d * 0.50, 1.10, 0, 0, 0), (0.03, 0.04, 0.50), METAL),
            _box_part('handle_lower', (-w * 0.36, d * 0.50, 0.46, 0, 0, 0), (0.03, 0.04, 0.34), METAL),
        ])
    return _box_part('body', (0, 0, FURNITURE_HEIGHT / 2, 0, 0, 0),
                     (0.5, 0.5, FURNITURE_HEIGHT), '0.48 0.55 0.59 1')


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
      <gui><camera name="overview"><pose>{gx} {gy} 27.0 0 1.570796 1.570796</pose>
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
    # Leave exterior cells occupied for Nav2, and show them as unknown in RViz.
    display_grid = Image.new('L', (width, height), 205)
    painter = ImageDraw.Draw(grid)
    display_painter = ImageDraw.Draw(display_grid)

    def paint(points, value):
        pixels = [(round((x - ox) / resolution), height - 1 - round((y - oy) / resolution))
                  for x, y in points]
        painter.polygon(pixels, fill=value)
        display_painter.polygon(pixels, fill=value)

    west, south, east, north = OFFICE_BOUNDS
    sw, se, ne, nw = (west, south), (east, south), (east, north), (west, north)
    paint([sw, se, ne, nw], 254)

    walls = {
        f'wall_{index}': (vertices[a], vertices[b])
        for index, (a, b, _) in enumerate(level['walls'])
        if (a, b) in INTERIOR_WALLS
    }
    walls.update({
        'outer_south': (sw, se), 'outer_east': (se, ne),
        'outer_north': (ne, nw), 'outer_west': (nw, sw),
        # Connect the east-side partitions to the new envelope without
        # introducing a passage around either end.
        'east_partition_extension': (vertices[15], (east, vertices[15][1])),
        'south_partition_extension': (vertices[19], (vertices[19][0], south)),
    })
    for name, ((x0, y0), (x1, y1)) in walls.items():
        x, y = (x0 + x1) / 2, (y0 + y1) / 2
        yaw = math.atan2(y1 - y0, x1 - x0)
        length = math.hypot(x1 - x0, y1 - y0) + 0.10
        box(world, name, x, y, 0.47, (length, 0.12, 0.94),
            '0.84 0.86 0.84 1', yaw, extra=_wall_details(length))
        paint(rectangle(x, y, length, 0.12, yaw), 0)

    left, bottom, right, top = WORKSTATION_BOUNDS
    workstation_x, workstation_y = (left + right) / 2, (bottom + top) / 2
    workstation_size = (right - left, top - bottom, FURNITURE_HEIGHT)
    furniture_color = '0.48 0.55 0.59 1'
    box(world, 'central_workstation_block', workstation_x, workstation_y,
        FURNITURE_HEIGHT / 2, workstation_size, furniture_color, visual=False)
    _central_workstations(world)
    paint(rectangle(workstation_x, workstation_y, *workstation_size[:2], 0.0), 0)

    footprints = {}
    item_poses = {}
    for index, item in enumerate(level['models']):
        family = next((name for name in FURNITURE_FOOTPRINTS if name in item['model_name']), None)
        if family is None or not item['static']:
            continue
        x, y = item['x'] * scale, -item['y'] * scale
        if not (left <= x <= right and bottom <= y <= top):
            footprints[index] = rectangle(x, y, *FURNITURE_FOOTPRINTS[family], item['yaw'])
            item_poses[index] = (x, y, item['yaw'], family)

    grouped = [index for indices, _ in PERIMETER_GROUPS.values() for index in indices]
    if sorted(grouped) != sorted(footprints):
        raise ValueError('Office furniture differs from the source layout used for perimeter groups.')

    for name, (indices, yaw) in PERIMETER_GROUPS.items():
        if name in OMITTED_FURNITURE:
            continue
        cos, sin = math.cos(yaw), math.sin(yaw)
        local = [(x * cos + y * sin, -x * sin + y * cos)
                 for index in indices for x, y in footprints[index]]
        u, v = zip(*local)
        center_u, center_v = (min(u) + max(u)) / 2, (min(v) + max(v)) / 2
        x, y = center_u * cos - center_v * sin, center_u * sin + center_v * cos
        offset_x, offset_y = EAST_WALL_OFFSETS.get(name, (0.0, 0.0))
        x, y = x + offset_x, y + offset_y
        width, depth = max(u) - min(u), max(v) - min(v)
        box(world, name, x, y, FURNITURE_HEIGHT / 2,
            (width, depth, FURNITURE_HEIGHT), furniture_color, yaw, visual=False)
        for index in indices:
            item_x, item_y, item_yaw, family = item_poses[index]
            _model(world, f'{name}_{index}', item_x, item_y, item_yaw,
                   _item_parts(family, index))
        paint(rectangle(x, y, width, depth, yaw), 0)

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
    for name, image in [('lab', grid), ('lab_display', display_grid)]:
        image.save(directory / f'{name}.pgm')
        (directory / f'{name}.yaml').write_text(yaml.safe_dump({
            'image': f'{name}.pgm', 'resolution': resolution, 'origin': [ox, oy, 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
        }))
