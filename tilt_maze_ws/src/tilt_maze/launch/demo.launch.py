"""Lance le monde Gazebo, le pont et les nœuds du labyrinthe."""

from pathlib import Path
import random
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tilt_maze.levels import load_level
from tilt_maze.maze_generator import generate_level, save_level
from tilt_maze.world_generator import build_world, load_config


def is_true(text):
    return text.strip().lower() in ('true', '1', 'yes')


def setup(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('tilt_maze'))
    config = share / 'config'
    level = argument('level')
    # Un nom désigne un niveau installé, un chemin un fichier de l'utilisateur.
    level_path = Path(level) if level.endswith('.yaml') else config / 'levels' / f'{level}.yaml'
    seed = int(argument('seed'))

    board, world = load_config(config)
    directory = Path(tempfile.mkdtemp(prefix='tilt_maze_'))
    notes = []
    if level == 'random':
        if seed < 0:
            seed = random.randrange(10000)
        level_path = directory / 'random.yaml'
        save_level(generate_level(seed), level_path, f'Labyrinthe aléatoire, graine {seed}.')
        notes.append(LogInfo(msg=f'Labyrinthe aléatoire : level:=random seed:={seed}'))
    world_path = directory / 'world.sdf'
    world_path.write_text(build_world(load_level(level_path), board, world, seed),
                          encoding='utf-8')

    gui = is_true(argument('gui'))
    gz_args = f'-r -v 2 {world_path}'
    if not gui:
        gz_args = '-s --headless-rendering ' + gz_args
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    def node(executable, parameters=(), **options):
        return Node(package='tilt_maze', executable=executable, output='screen',
                    parameters=[str(config / 'board.yaml'), *parameters, {'use_sim_time': True}],
                    **options)

    def bridge(name, filename):
        return Node(package='ros_gz_bridge', executable='parameter_bridge', name=name,
                    output='screen', parameters=[
                        {'config_file': str(config / filename), 'use_sim_time': True}])

    # Nom lu par Fast DDS 2, la version de Jazzy. Fast DDS 3 l'a renommé FASTDDS_...
    transport = SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                                       str(config / 'fastdds.xml'))
    actions = [*notes, transport, simulator, bridge('bridge', 'bridge.yaml')]
    outages = argument('camera_outages')
    disturb = is_true(argument('disturbance'))
    faulty = disturb or bool(outages)
    if faulty:
        actions.append(node('camera_fault_node', [
            str(config / 'disturbance.yaml'),
            {'outages': outages, 'disturb': disturb, 'seed': seed}]))
    if is_true(argument('control')):
        image_topic = '/camera/image_faulty' if faulty else '/camera/image_raw'
        actions += [
            node('vision_node', [str(config / 'vision.yaml')],
                 remappings=[('/camera/image_raw', image_topic)]),
            node('planner_node', [str(config / 'planner.yaml')]),
            node('controller_node', [str(config / 'planner.yaml'),
                                     str(config / 'controller.yaml')]),
        ]
    if is_true(argument('debug')):
        actions.append(node('debug_view_node', [str(config / 'planner.yaml')]))
    if gui and is_true(argument('debug')):
        actions.append(Node(package='rqt_image_view', executable='rqt_image_view',
                            arguments=['/maze/debug/image']))
    if is_true(argument('evaluate')):
        evaluator = node('evaluator_node', [
            {'report': argument('report'), 'level': level, 'level_file': str(level_path),
             'seed': seed, 'disturb': disturb}])
        actions += [
            bridge('evaluation_bridge', 'bridge_evaluation.yaml'), evaluator,
            RegisterEventHandler(OnProcessExit(
                target_action=evaluator,
                on_exit=[EmitEvent(event=Shutdown(reason='évaluation terminée'))])),
        ]
    return actions


def generate_launch_description():
    arguments = (
        ('level', 'maze', "open, maze, blocked, random, ou chemin d'un fichier .yaml"),
        ('gui', 'true', 'affiche Gazebo et la vue de diagnostic'),
        ('seed', '-1', 'graine du décalage de départ, et du labyrinthe si level:=random'),
        ('control', 'true', 'lance la vision, la planification et la commande'),
        ('disturbance', 'false', 'ajoute bruit, flou et lumière variable aux images'),
        ('camera_outages', '', 'coupures simulées, début:durée en s, ex. 8.0:0.5,20:1'),
        ('debug', 'true', 'publie la vue annotée /maze/debug/image'),
        ('evaluate', 'false', 'compare la vision aux poses exactes du simulateur'),
        ('report', '', "fichier CSV complété par l'évaluateur"),
    )
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, default, text in arguments),
        OpaqueFunction(function=setup)])
