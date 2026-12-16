"""Generate the multi-workstation office Gazebo world and matching Nav2 grid."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw
import yaml


MAP_CENTER = (12.0, -7.0)

# Three robots start in the west/east functional zones of the open-plan office.
HOMES = {
    'robot1': (9.65, -5.35, -math.pi / 2),
    'robot2': (20.15, -5.75, math.pi / 2),
    'robot3': (21.60, -8.40, math.pi),
}
HOME_SIDES = {'robot1': 'W', 'robot2': 'E', 'robot3': 'E'}
ROBOT_COLORS = {
    'robot1': (0.13, 0.63, 0.97),
    'robot2': (1.0, 0.52, 0.24),
    'robot3': (0.72, 0.55, 0.99),
}
STATIONS = {
    'W1': (7.55, -5.65, 0.0),          # west open office aisle
    'W2': (4.85, -4.50, 0.0),          # west meeting room
    'W3': (3.40, -9.90, 0.0),          # west pantry / break area
    'W4': (6.40, -9.40, math.pi / 2),  # west storage aisle (bypass branch)
    'E1': (18.20, -2.70, 0.0),         # east open office north
    'E2': (17.10, -5.30, 0.0),         # east office approach
    'E3': (20.85, -8.15, 0.0),         # east equipment / server room (urgent)
    'E4': (21.00, -9.35, -math.pi / 2),
    'E5': (20.70, -10.35, -math.pi / 2),
}
BAYS = {
    'W': {'robot1': (10.15, -6.25, 0.0), 'robot2': (9.55, -7.15, 0.0), 'robot3': (9.55, -6.15, 0.0)},
    'E': {'robot1': (17.50, -6.85, math.pi), 'robot2': (17.15, -6.10, math.pi), 'robot3': (18.10, -7.20, math.pi)},
}
# Eastbound returns diverge toward different east-side stations after crossing.
EAST_RETURN_CLEARANCE = {
    'robot2': (19.75, -6.0, 1),
    'robot3': (20.00, -7.80, -1),
}
ROUTES = {
    'corridor': ((10.80, -7.00), (16.50, -7.00)),
    'bypass': ((9.30, -11.30), (18.75, -11.30)),
}

WALL = '0.86 0.87 0.84 1'
PARTITION = '0.63 0.76 0.82 1'
FLOOR = '0.60 0.65 0.68 1'
CARPET = '0.36 0.45 0.54 1'
WOOD_FLOOR = '0.58 0.44 0.30 1'
PANTRY_FLOOR = '0.78 0.76 0.70 1'
DESK_WOOD = '0.62 0.45 0.28 1'
DARK_WOOD = '0.42 0.30 0.20 1'
METAL = '0.24 0.27 0.30 1'
BLACK = '0.06 0.07 0.09 1'
SCREEN = '0.10 0.13 0.18 1'
WHITE = '0.92 0.93 0.94 1'
FABRIC_BLUE = '0.17 0.30 0.46 1'
FABRIC_GREY = '0.34 0.37 0.41 1'
FABRIC_GREEN = '0.20 0.42 0.35 1'


def crossing_segment(side, route):
    points = ROUTES[route]
    return points if side == 'W' else points[::-1]


def inside_corridor(position):
    (west_x, y), (east_x, _) = ROUTES['corridor']
    return west_x + 0.25 < position[0] < east_x - 0.25 and abs(position[1] - y) < 0.45


def rectangle(x, y, width, depth, yaw):
    cos, sin = math.cos(yaw), math.sin(yaw)
    return [
        (x + u * cos - v * sin, y + u * sin + v * cos)
        for u, v in [(-width / 2, -depth / 2), (width / 2, -depth / 2),
                     (width / 2, depth / 2), (-width / 2, depth / 2)]
    ]


def box(world, name, x, y, z, size, color, yaw=0.0, collision=True):
    geometry = f'<geometry><box><size>{" ".join(map(str, size))}</size></box></geometry>'
    collider = f'<collision name="collision">{geometry}</collision>' if collision else ''
    world.append(ET.fromstring(f'''<model name="{name}"><static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose><link name="body">{collider}
      <visual name="visual">{geometry}<material><ambient>{color}</ambient>
      <diffuse>{color}</diffuse></material></visual></link></model>'''))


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


def _tree_visual(name, mesh_file, branch_material, bark_material, x, y, z, scale, yaw=0.0):
    """Add textured tree branch and bark submeshes from the local tree models."""
    def visual(part, submesh, material):
        return (f'<visual name="v_{name}_{part}"><pose>{x} {y} {z} 0 0 {yaw}</pose>'
                f'<geometry><mesh><uri>model://office_props/meshes/{mesh_file}</uri>'
                f'<scale>{scale} {scale} {scale}</scale>'
                f'<submesh><name>{submesh}</name></submesh></mesh></geometry>'
                f'<material><script><uri>model://office_props/materials/scripts</uri>'
                f'<uri>model://office_props/materials/textures</uri>'
                f'<name>{material}</name></script></material></visual>')
    return (visual('branch', 'Branch', branch_material) +
            visual('bark', 'Bark', bark_material))


def _model(world, name, x, y, yaw, body):
    world.append(ET.fromstring(f'''<model name="{name}"><static>true</static>
      <pose>{x} {y} 0 0 0 {yaw}</pose><link name="body">{body}</link></model>'''))


def _include(world, model_name, x, y, yaw=0.0, z=0.0, name=None):
    world.append(ET.fromstring(f'<include><uri>model://{model_name}</uri>'
                               f'<name>{name or model_name}</name>'
                               f'<pose>{x} {y} {z} 0 0 {yaw}</pose></include>'))


def _workstation(world, paint_obstacle, name, x, y, yaw, fabric, variant=0):
    parts = []
    # Textured wood desk from the local WPR office furniture library.
    parts.append(_mesh_part('desk', 'table.dae', 0.0, 0.0, 0.0,
                            center_xy=(0.25, 0.6), yaw=math.pi / 2))
    # Low fabric divider on the far side of the desk, with metal edge trim.
    parts.append(_box_part('divider', (0, -0.27, 0.94, 0, 0, 0),
                           (1.16, 0.035, 0.28), '0.40 0.45 0.50 1'))
    parts.append(_box_part('divider_trim', (0, -0.27, 0.805, 0, 0, 0),
                           (1.18, 0.045, 0.025), METAL))
    # Desktop PC tower under the right side of the desk.
    parts.append(_box_part('pc_tower', (0.45, 0.02, 0.31, 0, 0, 0),
                           (0.18, 0.40, 0.58), '0.11 0.12 0.14 1'))
    parts.append(_box_part('pc_front', (0.45, 0.225, 0.31, 0, 0, 0),
                           (0.15, 0.02, 0.52), '0.18 0.19 0.21 1'))
    parts.append(_box_part('pc_led', (0.42, 0.238, 0.52, 0, 0, 0),
                           (0.025, 0.012, 0.025), '0.25 0.78 0.92 1'))
    parts.append(_box_part('pc_drive', (0.46, 0.238, 0.14, 0, 0, 0),
                           (0.10, 0.012, 0.035), '0.30 0.32 0.35 1'))

    # Monitors: some workstations have dual displays, others a single display.
    if variant % 3 == 1:
        monitor_centers = (-0.27, 0.27)
        panel_width = 0.47
    else:
        monitor_centers = (0.02 if variant % 2 else -0.02,)
        panel_width = 0.60
    for index, cx in enumerate(monitor_centers):
        prefix = f'monitor_{index}'
        parts.append(_box_part(f'{prefix}_base', (cx, -0.10, 0.792, 0, 0, 0),
                               (0.26, 0.17, 0.015), '0.16 0.17 0.19 1'))
        parts.append(_cylinder_part(f'{prefix}_neck', (cx, -0.15, 0.88, 0, 0, 0),
                                    0.022, 0.18, METAL))
        parts.append(_box_part(f'{prefix}_hinge', (cx, -0.16, 0.97, 0, 0, 0),
                               (0.11, 0.045, 0.055), BLACK))
        # Tilt the screen slightly upward (roll) so it reads as a display from above.
        parts.append(_box_part(f'{prefix}_frame', (cx, -0.185, 1.075, 0.22, 0, 0),
                               (panel_width, 0.035, 0.36), '0.075 0.082 0.10 1'))
        parts.append(_box_part(f'{prefix}_screen', (cx, -0.162, 1.075, 0.22, 0, 0),
                               (panel_width - 0.055, 0.012, 0.305), '0.14 0.33 0.46 1'))
        parts.append(_box_part(f'{prefix}_window', (cx - panel_width * 0.16, -0.154, 1.10, 0.22, 0, 0),
                               (panel_width * 0.42, 0.008, 0.18), '0.72 0.82 0.88 1'))
        parts.append(_box_part(f'{prefix}_bar', (cx + panel_width * 0.24, -0.154, 1.01, 0.22, 0, 0),
                               (panel_width * 0.26, 0.008, 0.06), '0.24 0.56 0.68 1'))
        parts.append(_box_part(f'{prefix}_led', (cx, -0.166, 0.90, 0.22, 0, 0),
                               (0.025, 0.008, 0.012), '0.30 0.82 0.95 1'))

    # Full keyboard with individual key caps and a space bar.
    parts.append(_box_part('kb_base', (0.02, 0.115, 0.793, 0, 0, 0),
                           (0.43, 0.16, 0.016), '0.15 0.16 0.18 1'))
    for row in range(4):
        for col in range(11):
            key_x = -0.175 + col * 0.035
            key_y = 0.065 + row * 0.032
            shade = '0.26 0.29 0.32 1' if (row + col) % 5 == 0 else '0.065 0.075 0.095 1'
            parts.append(_box_part(f'key_{row}_{col}', (key_x, key_y, 0.804, 0, 0, 0),
                                   (0.027, 0.024, 0.010), shade))
    parts.append(_box_part('kb_space', (0.03, 0.045, 0.804, 0, 0, 0),
                           (0.16, 0.021, 0.010), '0.065 0.075 0.095 1'))
    # Mouse with a rounded top.
    parts.append(_box_part('mouse_base', (0.31, 0.105, 0.792, 0, 0, 0),
                           (0.055, 0.095, 0.018), '0.15 0.16 0.18 1'))
    parts.append(_sphere_part('mouse_top', (0.31, 0.105, 0.808, 0, 0, 0),
                              0.034, '0.20 0.22 0.25 1'))
    # Desk accessories vary between workstations.
    parts.append(_box_part('notebook', (-0.43, 0.10, 0.792, 0, 0, 0.12),
                           (0.18, 0.25, 0.016), WHITE))
    parts.append(_box_part('notebook_cover', (-0.43, 0.10, 0.802, 0, 0, 0.12),
                           (0.18, 0.25, 0.004), '0.30 0.42 0.55 1'))
    parts.append(_cylinder_part('mug', (0.45, -0.07, 0.835, 0, 0, 0),
                                0.045, 0.11, '0.88 0.87 0.82 1'))
    parts.append(_box_part('sticky_yellow', (-0.53, -0.10, 0.793, 0, 0, 0.10),
                           (0.075, 0.075, 0.006), '0.95 0.84 0.28 1'))
    parts.append(_box_part('sticky_pink', (-0.53, -0.02, 0.793, 0, 0, -0.06),
                           (0.075, 0.075, 0.006), '0.93 0.52 0.62 1'))
    parts.append(_cylinder_part('pen_cup', (-0.49, 0.27, 0.83, 0, 0, 0),
                                0.045, 0.10, '0.22 0.30 0.38 1'))
    for pen_i, (dx, dy, color) in enumerate(((0.012, 0.006, '0.12 0.20 0.45 1'),
                                             (-0.014, -0.008, '0.76 0.22 0.16 1'),
                                             (0.002, -0.015, '0.18 0.55 0.28 1'))):
        parts.append(_cylinder_part(f'pen_{pen_i}', (-0.49 + dx, 0.27 + dy, 0.90, 0.08 * pen_i, 0.05, 0),
                                    0.009, 0.16, color))
    if variant % 2 == 0:
        # Articulated desk lamp.
        parts.append(_cylinder_part('lamp_base', (0.50, -0.16, 0.798, 0, 0, 0),
                                    0.075, 0.025, '0.18 0.19 0.21 1'))
        parts.append(_cylinder_part('lamp_arm_1', (0.50, -0.16, 0.98, 0.15, 0.25, 0),
                                    0.013, 0.38, METAL))
        parts.append(_cylinder_part('lamp_arm_2', (0.43, -0.10, 1.20, 0.9, -0.3, 0),
                                    0.012, 0.28, METAL))
        parts.append(_cylinder_part('lamp_shade', (0.34, -0.04, 1.20, 0.5, 0.4, 0),
                                    0.085, 0.10, '0.24 0.26 0.29 1'))
        parts.append(_sphere_part('lamp_bulb', (0.34, -0.04, 1.155, 0, 0, 0),
                                  0.038, '0.98 0.92 0.70 1'))
    if variant % 3 == 2:
        # Small desktop potted conifer with textured foliage.
        parts.append(_cylinder_part('desk_pot', (0.50, 0.08, 0.818, 0, 0, 0),
                                    0.052, 0.075, '0.78 0.74 0.68 1'))
        parts.append(_cylinder_part('desk_pot_rim', (0.50, 0.08, 0.858, 0, 0, 0),
                                    0.058, 0.018, '0.65 0.58 0.50 1'))
        parts.append(_cylinder_part('desk_soil', (0.50, 0.08, 0.865, 0, 0, 0),
                                    0.046, 0.012, '0.18 0.13 0.09 1'))
        parts.append(_tree_visual('desk_bonsai', 'pine_tree.dae',
                                  'Office/PineBranch', 'Office/PineBark',
                                  0.50, 0.08, 0.852, 0.055, variant * 0.7))
    # Textured wooden chair with a fabric seat cushion.
    parts.append(_mesh_part('chair_mesh', 'chair.dae', 0.0, 0.86, 0.0,
                            center_xy=(0.24, 0.225), yaw=-math.pi / 2))
    parts.append(_box_part('chair_cushion', (0.0, 0.86, 0.505, 0, 0, -math.pi / 2),
                           (0.39, 0.37, 0.045), fabric))
    # Single collision volume covers the desk and the tucked chair footprint.
    parts.append(_box_part('collision', (0.0, 0.38, 0.42, 0, 0, 0), (1.35, 1.48, 0.84), BLACK, collision=True))
    _model(world, name, x, y, yaw, ''.join(parts))
    paint_obstacle(x - 0.38 * math.sin(yaw), y + 0.38 * math.cos(yaw), 1.35, 1.48, yaw)


def _meeting_table(world, paint_obstacle, x, y, yaw=0.0):
    parts = []
    # Detailed wood table scaled to a boardroom size.
    parts.append(_mesh_part('meeting_table_mesh', 'table.dae', 0.0, 0.0, 0.0,
                            center_xy=(0.25, 0.6), yaw=math.pi / 2, scale=(1.8, 1.7, 0.98)))
    parts.append(_box_part('conference_phone', (0, 0.04, 0.795, 0, 0, 0),
                           (0.26, 0.22, 0.045), '0.12 0.13 0.15 1'))
    parts.append(_box_part('papers_a', (-0.48, -0.08, 0.79, 0, 0, 0.15),
                           (0.28, 0.20, 0.012), WHITE))
    parts.append(_box_part('papers_b', (0.42, 0.10, 0.79, 0, 0, -0.12),
                           (0.24, 0.18, 0.012), '0.90 0.91 0.86 1'))
    parts.append(_cylinder_part('meeting_mug_a', (-0.12, 0.16, 0.83, 0, 0, 0),
                                0.043, 0.10, '0.88 0.87 0.82 1'))
    parts.append(_cylinder_part('meeting_mug_b', (0.65, -0.12, 0.83, 0, 0, 0),
                                0.043, 0.10, '0.22 0.35 0.52 1'))
    for chair_index, (cx, cy, chair_yaw) in enumerate((
        (-0.55, -0.72, math.pi / 2), (0.0, -0.72, math.pi / 2), (0.55, -0.72, math.pi / 2),
        (-0.55, 0.72, -math.pi / 2), (0.0, 0.72, -math.pi / 2), (0.55, 0.72, -math.pi / 2),
    )):
        parts.append(_mesh_part(f'meeting_chair_{chair_index}', 'chair.dae', cx, cy, 0.0,
                                center_xy=(0.24, 0.225), yaw=chair_yaw))
    parts.append(_box_part('collision', (0, 0, 0.40, 0, 0, 0), (2.0, 2.0, 0.80), BLACK, collision=True))
    _model(world, 'meeting_table', x, y, yaw, ''.join(parts))
    paint_obstacle(x, y, 2.0, 2.0, yaw)


def _pantry_counter(world, paint_obstacle):
    parts = []
    # Counter run along the west wall, facing east into the pantry.
    parts.append(_box_part('base_cabinet', (0, 0, 0.45, 0, 0, 0), (0.74, 2.32, 0.86), '0.76 0.77 0.74 1'))
    parts.append(_box_part('counter_top', (0.02, 0, 0.92, 0, 0, 0), (0.82, 2.40, 0.06), '0.24 0.26 0.28 1'))
    for i, cy in enumerate((-0.88, -0.30, 0.28, 0.86)):
        parts.append(_box_part(f'door_{i}', (0.38, cy, 0.46, 0, 0, 0),
                               (0.025, 0.53, 0.76), '0.82 0.83 0.80 1'))
        parts.append(_box_part(f'door_handle_{i}', (0.40, cy - 0.16, 0.50, 0, 0, 0),
                               (0.025, 0.03, 0.14), METAL))
    # Sink and faucet.
    parts.append(_box_part('sink', (0.02, 0.72, 0.955, 0, 0, 0), (0.40, 0.42, 0.025), '0.30 0.33 0.36 1'))
    parts.append(_cylinder_part('faucet', (-0.12, 0.72, 1.05, 0, 0, 0), 0.018, 0.24, METAL))
    # Coffee machine and microwave.
    parts.append(_box_part('coffee_machine', (0.06, -0.82, 1.10, 0, 0, 0),
                           (0.36, 0.38, 0.34), '0.12 0.13 0.15 1'))
    parts.append(_box_part('coffee_glow', (0.25, -0.82, 1.10, 0, 0, 0),
                           (0.015, 0.20, 0.10), '0.78 0.33 0.14 1'))
    parts.append(_box_part('microwave', (0.02, 0.10, 1.10, 0, 0, 0),
                           (0.38, 0.52, 0.32), '0.68 0.70 0.72 1'))
    parts.append(_box_part('microwave_window', (0.215, 0.10, 1.10, 0, 0, 0),
                           (0.012, 0.34, 0.22), '0.10 0.12 0.15 1'))
    parts.append(_box_part('collision', (0, 0, 0.48, 0, 0, 0), (0.82, 2.40, 0.96), BLACK, collision=True))
    _model(world, 'pantry_counter', 1.60, -9.15, 0.0, ''.join(parts))
    paint_obstacle(1.60, -9.15, 0.86, 2.42, 0.0)


def _lounge_chair(world, paint_obstacle, name, x, y, yaw, fabric):
    parts = [
        _mesh_part('chair_mesh', 'chair.dae', 0.0, 0.0, 0.0,
                   center_xy=(0.24, 0.225), yaw=0.0),
        _box_part('chair_cushion', (0.0, 0.0, 0.505, 0, 0, 0),
                  (0.39, 0.37, 0.045), fabric),
        _box_part('collision', (0, 0, 0.42, 0, 0, 0), (0.62, 0.62, 0.84), BLACK, collision=True),
    ]
    _model(world, name, x, y, yaw, ''.join(parts))
    paint_obstacle(x, y, 0.62, 0.62, yaw)


def _reception_desk(world, paint_obstacle, x, y):
    parts = []
    parts.append(_box_part('front_panel', (0, 0.28, 0.52, 0, 0, 0), (2.3, 0.12, 1.00), DESK_WOOD))
    parts.append(_box_part('front_inset', (0, 0.345, 0.56, 0, 0, 0),
                           (2.05, 0.02, 0.64), '0.48 0.35 0.23 1'))
    parts.append(_box_part('desk_top', (0, 0, 1.00, 0, 0, 0), (2.4, 0.78, 0.06), DARK_WOOD))
    parts.append(_box_part('side_left', (-1.10, -0.05, 0.50, 0, 0, 0), (0.10, 0.68, 0.96), DESK_WOOD))
    parts.append(_box_part('side_right', (1.10, -0.05, 0.50, 0, 0, 0), (0.10, 0.68, 0.96), DESK_WOOD))
    # Reception monitor with bezel, screen, stand and small logo light.
    parts.append(_box_part('monitor_base', (-0.62, -0.10, 1.035, 0, 0, 0),
                           (0.25, 0.16, 0.015), BLACK))
    parts.append(_cylinder_part('monitor_neck', (-0.62, -0.14, 1.12, 0, 0, 0), 0.022, 0.15, METAL))
    parts.append(_box_part('monitor_frame', (-0.62, -0.165, 1.30, 0.22, 0, 0),
                           (0.58, 0.035, 0.35), '0.075 0.082 0.10 1'))
    parts.append(_box_part('monitor_screen', (-0.62, -0.143, 1.30, 0.22, 0, 0),
                           (0.52, 0.012, 0.295), '0.14 0.33 0.46 1'))
    parts.append(_box_part('monitor_window', (-0.70, -0.135, 1.32, 0.22, 0, 0),
                           (0.20, 0.008, 0.16), '0.72 0.82 0.88 1'))
    parts.append(_box_part('monitor_led', (-0.62, -0.146, 1.13, 0.22, 0, 0),
                           (0.025, 0.008, 0.012), '0.30 0.82 0.95 1'))
    # Keyboard with keys and a phone / visitor log on the counter.
    parts.append(_box_part('keyboard_base', (0.25, -0.04, 1.035, 0, 0, 0),
                           (0.43, 0.16, 0.016), '0.15 0.16 0.18 1'))
    for row in range(4):
        for col in range(11):
            parts.append(_box_part(f'rec_key_{row}_{col}',
                                   (0.07 + col * 0.035, -0.095 + row * 0.032, 1.046, 0, 0, 0),
                                   (0.027, 0.024, 0.010),
                                   '0.26 0.29 0.32 1' if (row + col) % 5 == 0 else '0.065 0.075 0.095 1'))
    parts.append(_box_part('phone', (0.80, 0.01, 1.06, 0, 0, -0.15),
                           (0.20, 0.24, 0.045), '0.13 0.14 0.16 1'))
    parts.append(_box_part('phone_handset', (0.80, -0.04, 1.09, 0, 0, -0.15),
                           (0.06, 0.21, 0.035), '0.20 0.21 0.24 1'))
    parts.append(_box_part('visitor_log', (0.34, 0.27, 1.035, 0, 0, 0.08),
                           (0.22, 0.30, 0.016), '0.92 0.92 0.88 1'))
    parts.append(_mesh_part('reception_chair_mesh', 'chair.dae', 0.0, -0.72, 0.0,
                            center_xy=(0.24, 0.225), yaw=math.pi / 2))
    parts.append(_box_part('reception_cushion', (0.0, -0.72, 0.505, 0, 0, math.pi / 2),
                           (0.39, 0.37, 0.045), FABRIC_GREY))
    parts.append(_box_part('collision', (0, -0.05, 0.45, 0, 0, 0), (2.4, 1.55, 0.90), BLACK, collision=True))
    _model(world, 'reception_desk', x, y, 0.0, ''.join(parts))
    paint_obstacle(x, y - 0.05, 2.4, 1.55, 0.0)


def _plant(world, paint_obstacle, name, x, y, tree='oak', scale=0.17, yaw=0.0):
    parts = [
        _cylinder_part('saucer', (0, 0, 0.012, 0, 0, 0), 0.215, 0.022, '0.38 0.36 0.33 1'),
        _cylinder_part('pot', (0, 0, 0.24, 0, 0, 0), 0.18, 0.43, '0.72 0.69 0.64 1'),
        _cylinder_part('pot_band', (0, 0, 0.36, 0, 0, 0), 0.188, 0.07, '0.42 0.39 0.35 1'),
        _cylinder_part('pot_rim', (0, 0, 0.47, 0, 0, 0), 0.205, 0.05, '0.64 0.61 0.56 1'),
        _cylinder_part('soil', (0, 0, 0.495, 0, 0, 0), 0.17, 0.025, '0.17 0.13 0.09 1'),
    ]
    if tree == 'pine':
        parts.append(_tree_visual('tree', 'pine_tree.dae',
                                  'Office/PineBranch', 'Office/PineBark',
                                  0.0, 0.0, 0.49, scale, yaw))
    else:
        parts.append(_tree_visual('tree', 'oak_tree.dae',
                                  'Office/OakBranch', 'Office/OakBark',
                                  0.0, 0.0, 0.49, scale, yaw))
    parts.append(_box_part('collision', (0, 0, 0.55, 0, 0, 0), (0.42, 0.42, 1.10), BLACK, collision=True))
    _model(world, name, x, y, 0.0, ''.join(parts))
    paint_obstacle(x, y, 0.44, 0.44, 0.0)


def make_world(directory, repository=None):
    directory = Path(directory)
    del repository  # The office scene is self-contained and uses local Gazebo models.

    root = ET.fromstring(f'''<sdf version="1.6"><world name="open_rmf_office">
      <scene><ambient>0.78 0.80 0.82 1</ambient><background>0.07 0.11 0.16 1</background>
        <shadows>false</shadows></scene>
      <gui><camera name="overview"><pose>{MAP_CENTER[0]} {MAP_CENTER[1]} 24.0 0 1.570796 0</pose>
        <view_controller>orbit</view_controller></camera></gui>
      <physics type="ode"><max_step_size>0.004</max_step_size>
        <real_time_update_rate>250</real_time_update_rate></physics>
      <light name="sun" type="directional"><diffuse>0.93 0.92 0.88 1</diffuse>
        <direction>-0.25 0.15 -1</direction></light>
    </world></sdf>''')
    world = root.find('world')

    resolution, ox, oy = 0.04, 0.0, -14.0
    width, height = 600, 350
    grid = Image.new('L', (width, height), 0)
    display_grid = Image.new('L', (width, height), 205)
    painter = ImageDraw.Draw(grid)
    display_painter = ImageDraw.Draw(display_grid)

    def paint_rect(x, y, w, d, yaw=0.0, value=0):
        points = [(round((px - ox) / resolution), height - 1 - round((py - oy) / resolution))
                  for px, py in rectangle(x, y, w, d, yaw)]
        painter.polygon(points, fill=value)
        display_painter.polygon(points, fill=value)

    def paint_obstacle(x, y, w, d, yaw=0.0):
        paint_rect(x, y, w, d, yaw, 0)

    # Interior floor (free) and exterior area stays occupied/unknown.
    paint_rect(12.0, -7.0, 21.84, 11.84, 0.0, 254)
    box(world, 'floor', 12.0, -7.0, -0.03, (24.0, 14.0, 0.06), FLOOR)
    # Decorative floor finishes (visual only).
    box(world, 'central_carpet', 13.55, -9.05, 0.001, (6.1, 2.9, 0.012), CARPET, collision=False)
    box(world, 'meeting_wood_floor', 3.5, -3.1, 0.001, (4.84, 4.08, 0.012), WOOD_FLOOR, collision=False)
    box(world, 'pantry_floor', 4.2, -9.2, 0.001, (5.4, 2.7, 0.012), PANTRY_FLOOR, collision=False)
    box(world, 'north_lounge_floor', 13.6, -3.0, 0.001, (5.6, 4.1, 0.012), '0.50 0.53 0.55 1', collision=False)

    def add_wall(name, x0, y0, x1, y1, thickness=0.16, height=1.45, color=WALL):
        x, y = (x0 + x1) / 2, (y0 + y1) / 2
        yaw = math.atan2(y1 - y0, x1 - x0)
        length = math.dist((x0, y0), (x1, y1))
        box(world, name, x, y, height / 2, (length + thickness * 0.5, thickness, height), color, yaw)
        paint_obstacle(x, y, length + thickness * 0.5, thickness, yaw)

    add_wall('west_wall', 1.0, -1.0, 1.0, -13.0)
    add_wall('east_wall', 23.0, -1.0, 23.0, -13.0)
    add_wall('north_wall', 1.0, -1.0, 23.0, -1.0)
    add_wall('south_wall', 1.0, -13.0, 23.0, -13.0)
    # West meeting room partition with a 1.5 m door opening.
    add_wall('meeting_south_wall', 1.0, -5.2, 6.0, -5.2, thickness=0.14, height=1.35, color=PARTITION)
    add_wall('meeting_east_south', 6.0, -5.2, 6.0, -4.6, thickness=0.14, height=1.35, color=PARTITION)
    add_wall('meeting_east_north', 6.0, -3.1, 6.0, -1.0, thickness=0.14, height=1.35, color=PARTITION)
    # Skirting strips are visual details only.
    for name, x, y, size in (
        ('skirt_north', 12.0, -1.105, (21.8, 0.05, 0.14)),
        ('skirt_south', 12.0, -12.895, (21.8, 0.05, 0.14)),
        ('skirt_west', 1.105, -7.0, (0.05, 11.8, 0.14)),
        ('skirt_east', 22.895, -7.0, (0.05, 11.8, 0.14)),
    ):
        box(world, name, x, y, 0.07, size, '0.31 0.34 0.36 1', collision=False)

    # Workstations: west open office (4), central open office (4), east open office (4).
    for i, (x, y, yaw) in enumerate((
        (7.80, -2.00, math.pi), (7.80, -4.70, 0.0),
    )):
        _workstation(world, paint_obstacle, f'west_desk_{i}', x, y, yaw,
                     FABRIC_BLUE if i % 2 == 0 else FABRIC_GREY, variant=i)
    for i, (x, y, yaw) in enumerate((
        (11.55, -8.90, 0.0), (12.90, -8.90, 0.0),
        (14.25, -8.90, 0.0), (15.60, -8.90, 0.0),
    )):
        _workstation(world, paint_obstacle, f'central_desk_{i}', x, y, yaw,
                     FABRIC_GREEN if i % 2 == 0 else FABRIC_GREY, variant=i + 2)
    for i, (x, y, yaw) in enumerate((
        (20.35, -2.00, math.pi), (21.70, -2.00, math.pi),
        (20.35, -4.70, 0.0), (21.70, -4.70, 0.0),
    )):
        _workstation(world, paint_obstacle, f'east_desk_{i}', x, y, yaw,
                     FABRIC_BLUE if i % 2 == 0 else FABRIC_GREY, variant=i + 1)

    _meeting_table(world, paint_obstacle, 3.10, -2.95)
    box(world, 'meeting_tv', 3.1, -1.13, 1.35, (1.5, 0.05, 0.75), BLACK, collision=False)
    box(world, 'meeting_tv_screen', 3.1, -1.095, 1.35, (1.38, 0.02, 0.63), '0.13 0.22 0.30 1', collision=False)

    _pantry_counter(world, paint_obstacle)
    _include(world, 'cafe_table', 3.6, -8.6, name='pantry_cafe_table')
    paint_obstacle(3.6, -8.6, 0.95, 0.95)
    _lounge_chair(world, paint_obstacle, 'pantry_chair_w', 2.85, -8.6, math.pi / 2, FABRIC_BLUE)
    _lounge_chair(world, paint_obstacle, 'pantry_chair_e', 4.35, -8.6, -math.pi / 2, FABRIC_GREY)

    _reception_desk(world, paint_obstacle, 13.6, -4.55)

    # Local Gazebo library furniture (bookshelves and cabinets) around the walls.
    books = [
        (11.0, -1.32, 0.0), (12.1, -1.32, 0.0), (15.6, -1.32, 0.0), (16.6, -1.32, 0.0),
        (5.3, -12.72, math.pi), (6.4, -12.72, math.pi), (7.5, -12.72, math.pi),
        (10.6, -12.72, math.pi), (11.7, -12.72, math.pi), (12.8, -12.72, math.pi),
    ]
    for i, (x, y, yaw) in enumerate(books):
        _include(world, 'bookshelf', x, y, yaw, name=f'bookshelf_{i}')
        cx = x - math.sin(yaw) * (-0.195)
        cy = y + math.cos(yaw) * (-0.195)
        paint_obstacle(cx, cy, 0.95, 0.44, yaw)
    for i, (x, y) in enumerate(((22.62, -7.40), (22.62, -8.60), (22.62, -9.80))):
        _include(world, 'cabinet', x, y, 0.0, name=f'cabinet_{i}')
        paint_obstacle(x, y, 0.48, 0.48)

    _plant(world, paint_obstacle, 'plant_west', 1.45, -6.05, tree='oak', scale=0.15, yaw=0.5)
    _plant(world, paint_obstacle, 'plant_lobby', 15.85, -2.85, tree='oak', scale=0.17, yaw=1.4)
    _plant(world, paint_obstacle, 'plant_south', 14.15, -12.28, tree='pine', scale=0.25, yaw=0.4)
    _plant(world, paint_obstacle, 'plant_east', 19.20, -1.55, tree='oak', scale=0.16, yaw=2.2)

    # Route strips and inspection/charging pads are visual only.
    for route, ((x0, y), (x1, _)) in ROUTES.items():
        color = '0.95 0.65 0.15 1' if route == 'corridor' else '0.15 0.54 0.96 1'
        box(world, route, (x0 + x1) / 2, y, 0.009, (x1 - x0, 0.12, 0.004), color, collision=False)
        for index, x in enumerate((x0, x1)):
            box(world, f'{route}_gate_{index}', x, y, 0.009, (0.12, 0.48, 0.004), color, collision=False)
    for name, (x, y, _) in {**STATIONS, **HOMES}.items():
        color = '0.98 0.24 0.16 1' if name == 'E3' else '0.16 0.77 0.54 1'
        if name in HOMES:
            color = '0.63 0.74 0.88 1'
        box(world, f'mark_{name}', x, y, 0.009, (0.46, 0.46, 0.004), color, collision=False)

    ET.ElementTree(root).write(directory / 'lab.world', encoding='utf-8', xml_declaration=True)
    for name, image in [('lab', grid), ('lab_display', display_grid)]:
        image.save(directory / f'{name}.pgm')
        (directory / f'{name}.yaml').write_text(yaml.safe_dump({
            'image': f'{name}.pgm', 'resolution': resolution, 'origin': [ox, oy, 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
        }))
