from glob import glob

from setuptools import find_packages, setup

package_name = 'tilt_maze'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/config/levels', glob('config/levels/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Victor Mineto',
    maintainer_email='184491518+VictorMineto@users.noreply.github.com',
    description='Labyrinthe à plateau inclinable piloté par vision, simulé dans Gazebo.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'generate_world = tilt_maze.world_generator:main',
            'generate_maze = tilt_maze.maze_generator:main',
            'vision_node = tilt_maze.vision_node:main',
            'planner_node = tilt_maze.planner_node:main',
            'controller_node = tilt_maze.controller_node:main',
            'camera_fault_node = tilt_maze.camera_fault_node:main',
            'debug_view_node = tilt_maze.debug_view_node:main',
            'evaluator_node = tilt_maze.evaluator_node:main',
            'run_trials = tilt_maze.run_trials:main',
            'step_response = tilt_maze.step_response:main',
        ],
    },
)
