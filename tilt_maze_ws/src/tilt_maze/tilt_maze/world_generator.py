"""
Génère le monde SDF à partir d'un niveau et des dimensions du plateau.

Chaîne mécanique : socle fixe -> roulis (X) -> cadre -> tangage (Y) -> plateau.
Les deux axes se croisent au centre de la surface de jeu, qui reste donc
immobile dans le monde quelle que soit l'inclinaison.
"""

import argparse
import math
from pathlib import Path
import random

from tilt_maze.levels import cell_center, load_level, merge_walls
import yaml

COLORS = {
    'floor': '0.80 0.80 0.80',
    'neutral': '0.55 0.55 0.55',
    'dark': '0.15 0.15 0.15',
    'wall_top': '0.05 0.20 0.85',
    'goal': '0.05 0.70 0.15',
    'marker': '0.85 0.05 0.75',
    'ball': '1.00 0.42 0.02',
}
FRAME_X, FRAME_Y = 0.370, 0.310   # demi-dimensions du cadre portant les repères
FLOOR_THICKNESS = 0.010
RIM_THICKNESS = 0.015
PAINT = 0.0005                    # épaisseur des surfaces purement visuelles


def load_config(directory):
    """Réunit board.yaml (partagé avec les nœuds) et world.yaml."""
    directory = Path(directory)
    with (directory / 'board.yaml').open(encoding='utf-8') as stream:
        board = yaml.safe_load(stream)['/**']['ros__parameters']['board']
    with (directory / 'world.yaml').open(encoding='utf-8') as stream:
        return board, yaml.safe_load(stream)


def start_offset(seed, amplitude):
    """Décalage (dx, dy) reproductible du départ ; nul si seed est négatif."""
    if seed < 0:
        return 0.0, 0.0
    generator = random.Random(seed)
    return generator.uniform(-amplitude, amplitude), generator.uniform(-amplitude, amplitude)


def _material(color):
    rgb = COLORS[color]
    return (f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
            '<specular>0 0 0 1</specular></material>')


def _box(size):
    return '<box><size>{:.6g} {:.6g} {:.6g}</size></box>'.format(*size)


def _cylinder(radius, length):
    return f'<cylinder><radius>{radius}</radius><length>{length}</length></cylinder>'


def _visual(name, center, geometry, color):
    pose = '{:.6g} {:.6g} {:.6g} 0 0 0'.format(*center)
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry>{geometry}</geometry>'
            f'{_material(color)}<cast_shadows>false</cast_shadows></visual>')


def _collision(name, center, size, friction):
    pose = '{:.6g} {:.6g} {:.6g} 0 0 0'.format(*center)
    return (f'<collision name="{name}_collision"><pose>{pose}</pose>'
            f'<geometry>{_box(size)}</geometry>{_surface(friction)}</collision>')


def _surface(friction):
    return (f'<surface><friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction>'
            '<bounce><restitution_coefficient>0.05</restitution_coefficient></bounce></surface>')


def _inertial(mass, ixx, iyy, izz, z=0.0):
    return (f'<inertial><pose>0 0 {z} 0 0 0</pose><mass>{mass}</mass><inertia>'
            f'<ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def _box_inertial(mass, size, z=0.0):
    x, y, height = size
    return _inertial(mass, mass * (y * y + height * height) / 12,
                     mass * (x * x + height * height) / 12, mass * (x * x + y * y) / 12, z)


def _raised_block(name, center, size, height, friction):
    """Bloc plein : collision unique, corps neutre et dessus peint en bleu."""
    (x, y), (sx, sy) = center, size
    body = height - PAINT
    return ''.join((
        _collision(name, (x, y, height / 2), (sx, sy, height), friction),
        _visual(name + '_body', (x, y, body / 2), _box((sx, sy, body)), 'neutral'),
        _visual(name + '_top', (x, y, height - PAINT / 2), _box((sx, sy, PAINT)), 'wall_top'),
    ))


def _board_link(level, board, world):
    friction = world['friction']
    half_x, half_y = board['width'] / 2, board['height'] / 2
    height = board['wall_height']
    floor_size = (2 * FRAME_X, 2 * FRAME_Y, FLOOR_THICKNESS)
    parts = [
        _box_inertial(world['board_mass'], floor_size, -FLOOR_THICKNESS / 2),
        _collision('floor', (0, 0, -FLOOR_THICKNESS / 2), floor_size, friction),
        _visual('floor', (0, 0, -FLOOR_THICKNESS / 2), _box(floor_size), 'floor'),
    ]
    rim = RIM_THICKNESS
    for name, center, size in (
        ('rim_east', (half_x + rim / 2, 0), (rim, 2 * half_y + 2 * rim)),
        ('rim_west', (-half_x - rim / 2, 0), (rim, 2 * half_y + 2 * rim)),
        ('rim_north', (0, half_y + rim / 2), (2 * half_x, rim)),
        ('rim_south', (0, -half_y - rim / 2), (2 * half_x, rim)),
    ):
        parts.append(_raised_block(name, center, size, height, friction))

    cell = world['cell_size']
    for index, (i, j, rows, columns) in enumerate(merge_walls(level)):
        first = cell_center(i, j, cell)
        last = cell_center(i + rows - 1, j + columns - 1, cell)
        center = (first[0] + last[0]) / 2, (first[1] + last[1]) / 2
        parts.append(_raised_block(f'wall_{index}', center, (columns * cell, rows * cell),
                                   height, friction))

    goal = cell_center(*level.find('G'), cell)
    parts.append(_visual('goal', (*goal, 0), _cylinder(board['goal_radius'], PAINT), 'goal'))
    for index, (sx, sy) in enumerate(((-1, 1), (1, 1), (1, -1), (-1, -1))):
        center = (sx * board['marker_x'], sy * board['marker_y'], 0)
        parts.append(_visual(f'marker_{index}', center,
                             _cylinder(world['marker_radius'], PAINT), 'marker'))
    return ''.join(parts)


def _gimbal_link(world):
    x, y, bar = FRAME_X + 0.020, FRAME_Y + 0.020, 0.012
    visuals = ''.join((
        _visual('bar_north', (0, y, 0), _box((2 * x, bar, bar)), 'neutral'),
        _visual('bar_south', (0, -y, 0), _box((2 * x, bar, bar)), 'neutral'),
        _visual('bar_east', (x, 0, 0), _box((bar, 2 * y, bar)), 'neutral'),
        _visual('bar_west', (-x, 0, 0), _box((bar, 2 * y, bar)), 'neutral'),
    ))
    return _box_inertial(world['gimbal_mass'], (2 * x, 2 * y, bar)) + visuals


def _gui():
    """Fenêtre réduite à l'essentiel, cadrée sur le plateau."""
    def panel(filename, width, height, anchor):
        return f'''
      <plugin filename="{filename}" name="{filename}"><gz-gui>
        <property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property>
        <property type="double" key="width">{width}</property>
        <property type="double" key="height">{height}</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View">{anchor}</anchors>
      </gz-gui>{{content}}</plugin>'''

    hidden = ''.join(
        panel(name, 5, 5, '').format(content='')
        for name in ('GzSceneManager', 'InteractiveViewControl', 'CameraTracking'))
    control = panel(
        'WorldControl', 180, 72,
        '<line own="left" target="left"/><line own="bottom" target="bottom"/>').format(
        content='<play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>'
                '<use_event>true</use_event>')
    stats = panel(
        'WorldStats', 290, 110,
        '<line own="right" target="right"/><line own="bottom" target="bottom"/>').format(
        content='<sim_time>true</sim_time><real_time_factor>true</real_time_factor>')
    return f'''
    <gui fullscreen="false">
      <plugin filename="MinimalScene" name="3D View"><gz-gui>
        <title>3D View</title>
        <property type="bool" key="showTitleBar">false</property>
        <property type="string" key="state">docked</property>
      </gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <camera_pose>0 -0.55 0.95 0 0.90 1.5708</camera_pose>
      </plugin>{hidden}{control}{stats}
    </gui>'''


def _joint(name, parent, child, axis, max_tilt, joint):
    # La butée mécanique est un peu plus large que la limite de consigne.
    return f'''
      <joint name="{name}" type="revolute">
        <pose relative_to="{child}">0 0 0 0 0 0</pose>
        <parent>{parent}</parent><child>{child}</child>
        <axis><xyz>{axis}</xyz>
          <limit><lower>{-1.2 * max_tilt:.5f}</lower><upper>{1.2 * max_tilt:.5f}</upper></limit>
          <dynamics><damping>{joint['damping']}</damping></dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>{name}</joint_name>
        <topic>/tilt_maze/{name}_cmd</topic>
        <p_gain>{joint['p_gain']}</p_gain><i_gain>{joint['i_gain']}</i_gain><d_gain>0</d_gain>
        <i_max>{joint['max_torque']}</i_max><i_min>{-joint['max_torque']}</i_min>
        <cmd_max>{joint['max_torque']}</cmd_max><cmd_min>{-joint['max_torque']}</cmd_min>
      </plugin>'''


def build_world(level, board, world, seed=-1, speed=1.0):
    """Renvoie le texte SDF du monde. speed : temps simulé par temps réel."""
    surface = world['surface_height']
    radius, mass = board['ball_radius'], world['ball_mass']
    inertia = 0.4 * mass * radius ** 2      # sphère pleine : 2/5 m r²
    start = cell_center(*level.find('S'), world['cell_size'])
    offset = start_offset(seed, world['start_jitter'])
    ball_pose = f'{start[0] + offset[0]:.6f} {start[1] + offset[1]:.6f} {surface + radius:.6f}'
    camera = world['camera']
    post = FRAME_X + 0.040
    joints = (_joint('roll', 'base', 'gimbal', '1 0 0', board['max_tilt'], world['joint'])
              + _joint('pitch', 'gimbal', 'board', '0 1 0', board['max_tilt'], world['joint']))
    posts = ''.join(
        _visual(name, (x, 0, surface / 2), _box((0.02, 0.04, surface)), 'neutral')
        for name, x in (('post_east', post), ('post_west', -post)))
    pose_publisher = '''
      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_link_pose>{link}</publish_link_pose>
        <publish_model_pose>{model}</publish_model_pose>
        <publish_nested_model_pose>{model}</publish_nested_model_pose>
        <use_pose_vector_msg>true</use_pose_vector_msg>
        <update_frequency>200</update_frequency>
      </plugin>'''

    return f'''<?xml version="1.0"?>
<sdf version="1.10">
  <world name="tilt_maze">
    <gravity>0 0 -9.81</gravity>
    <physics name="default" type="ignored">
      <max_step_size>{world['physics_step']}</max_step_size>
      <real_time_factor>{speed}</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
{_gui()}
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient><background>0.2 0.2 0.2 1</background>
      <shadows>false</shadows><grid>false</grid>
    </scene>
    <light name="lamp" type="directional">
      <pose>0 0 3 0 0 0</pose><direction>0 0 -1</direction>
      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0 0 0 1</specular>
      <cast_shadows>false</cast_shadows>
    </light>

    <model name="ground"><static>true</static><link name="link">
      {_visual('ground', (0, 0, -0.005), _box((3, 3, 0.01)), 'dark')}
    </link></model>

    <model name="tilt_board">
      <link name="base">{_box_inertial(5.0, (0.8, 0.7, 0.02))}{posts}</link>
      <joint name="anchor" type="fixed"><parent>world</parent><child>base</child></joint>
      <link name="gimbal"><pose>0 0 {surface} 0 0 0</pose>{_gimbal_link(world)}</link>
      <link name="board"><pose>0 0 {surface} 0 0 0</pose>
        {_board_link(level, board, world)}
      </link>{joints}
      <plugin filename="gz-sim-joint-state-publisher-system"
              name="gz::sim::systems::JointStatePublisher">
        <topic>/tilt_maze/joint_states</topic>
        <joint_name>roll</joint_name><joint_name>pitch</joint_name>
        <update_rate>100</update_rate>
      </plugin>{pose_publisher.format(link='true', model='false')}
    </model>

    <model name="ball"><pose>{ball_pose} 0 0 0</pose>
      <link name="link">
        {_inertial(mass, inertia, inertia, inertia)}
        <collision name="ball_collision"><geometry><sphere><radius>{radius}</radius></sphere></geometry>
          {_surface(world['friction'])}</collision>
        {_visual('sphere', (0, 0, 0), f'<sphere><radius>{radius}</radius></sphere>', 'ball')}
      </link>{pose_publisher.format(link='false', model='true')}
    </model>

    <!-- Caméra fixe à la verticale : u vers +x du plateau, v vers -y. -->
    <model name="camera"><static>true</static>
      <pose>0 0 {surface + camera['height']} 0 {math.pi / 2} {math.pi / 2}</pose>
      <link name="link">
        <sensor name="rgb" type="camera">
          <always_on>true</always_on><update_rate>{camera['rate']}</update_rate>
          <topic>/camera/image_raw</topic>
          <camera>
            <camera_info_topic>/camera/camera_info</camera_info_topic>
            <horizontal_fov>{camera['horizontal_fov']}</horizontal_fov>
            <image><width>{camera['width_px']}</width><height>{camera['height_px']}</height>
              <format>R8G8B8</format></image>
            <clip><near>0.1</near><far>5.0</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
  </world>
</sdf>
'''


def main():
    parser = argparse.ArgumentParser(description='Génère le monde SDF du labyrinthe.')
    parser.add_argument('level', help='fichier YAML du niveau')
    parser.add_argument('output', help='fichier SDF à écrire')
    parser.add_argument('--config', required=True, help='répertoire de configuration')
    parser.add_argument('--seed', type=int, default=-1)
    arguments = parser.parse_args()
    board, world = load_config(arguments.config)
    text = build_world(load_level(arguments.level), board, world, arguments.seed)
    Path(arguments.output).write_text(text, encoding='utf-8')


if __name__ == '__main__':
    main()
