"""Petits outils communs aux nœuds ROS 2."""

import cv2
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tilt_maze.geometry import CameraModel, Grid
from tilt_maze.perception import BoardDimensions
from tilt_maze.planning import Planner

FRAME = 'board'
# Seul le message le plus récent compte (profondeur 1). La livraison est fiable
# car une image de 2,3 Mo voyage en dizaines de fragments : en best effort, un
# fragment perdu suffit à perdre l'image, soit une sur trois lors des essais.
LATEST = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.RELIABLE)
# Position de la bille : petit message à 30 Hz. En livraison fiable, un message
# perdu retient les suivants jusqu'à sa retransmission (0,5 s mesurée), et le
# contrôleur croit la bille perdue. Mieux vaut sauter une mesure.
FRESH = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                   reliability=ReliabilityPolicy.BEST_EFFORT)
# Carte, cible, chemin, état : conservés pour les abonnés tardifs.
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def now_seconds(node):
    return node.get_clock().now().nanoseconds * 1e-9


def on_time_reset(node, callback):
    """Appelle callback() si l'horloge recule. Garder la valeur renvoyée."""
    threshold = JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                              on_clock_change=False)
    return node.get_clock().create_jump_callback(
        threshold, post_callback=lambda jump: callback())


def require(node, name):
    """
    Lit un paramètre obligatoire.

    Pas de valeur par défaut dans le code : les réglages vivent dans config/ et
    un fichier oublié doit se voir tout de suite.
    """
    descriptor = ParameterDescriptor(dynamic_typing=True)
    value = node.declare_parameter(name, descriptor=descriptor).value
    if value is None:
        raise RuntimeError(f'paramètre {name} absent (fichier de config/ non chargé ?)')
    return value


def declare_dimensions(node):
    """Lit config/board.yaml."""
    return BoardDimensions(**{
        name: require(node, f'board.{name}') for name in BoardDimensions.__dataclass_fields__})


def declare_planning(node):
    """Lit la partie de planner.yaml qui définit la zone autorisée."""
    return {name: require(node, f'planning.{name}')
            for name in ('margin', 'preferred_clearance', 'wall_penalty', 'max_start_shift')}


def planner_from_message(message, dimensions, options):
    """Construit le planificateur à partir de l'OccupancyGrid reçue."""
    info = message.info
    grid = Grid(info.width * info.resolution, info.height * info.resolution, info.resolution)
    cells = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
    return Planner(cells, grid, dimensions.ball_radius, **options)


def camera_from_info(message):
    """
    Construit le modèle de caméra dans la convention de pixels d'OpenCV.

    Gazebo place le centre optique à largeur / 2, l'origine étant au coin de
    l'image. OpenCV compte depuis le centre du premier pixel : un demi-pixel
    d'écart, soit 0,5 mm sur le plateau.
    """
    distortion = np.array(message.d, dtype=np.float64) if len(message.d) else np.zeros(5)
    matrix = np.array(message.k, dtype=np.float64).reshape(3, 3)
    matrix[:2, 2] -= 0.5
    return CameraModel(matrix, distortion)


def run_node(node_class):
    """Point d'entrée commun : tourne jusqu'à Ctrl+C ou l'arrêt du lancement."""
    cv2.setNumThreads(1)    # plusieurs nœuds se partagent déjà les cœurs
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except RCLError:
        # Ctrl+C peut invalider le contexte pendant un publish en cours.
        if rclpy.ok():
            raise
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
