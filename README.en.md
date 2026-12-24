# Vision-controlled tilting maze

[![tests](https://github.com/VictorMineto/Computer-Vision-plateau-inclinable/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/VictorMineto/Computer-Vision-plateau-inclinable/actions/workflows/tests.yml)
 · [Français](README.md) · English

This is the classic wooden labyrinth game, with its ball and its board that tilts on
two axes, except that a program is playing. All it has to find its way is a camera
above the board.

Everything is simulated in Gazebo Harmonic. The code is written in Python, with ROS 2
Jazzy and OpenCV. Comments and detailed documentation are in French.

![Annotated view of a full run, sped up](docs/demo.gif)

*A full run, sped up about three times. The planned path is dashed, the ball's actual
path is orange.*

![The board in Gazebo: blue walls, orange ball, green target](docs/gazebo.png)

*The same maze in Gazebo.*

## How it works

The camera films the board 30 times per second. In the first images, the program finds
the walls and the target, then looks for a path. After that, it checks where the ball
is in every image and adjusts the tilt of the board.

```mermaid
flowchart TD
    camera[Camera] --> vision[Vision]
    vision -->|walls and target| path[Path search]
    vision -->|ball position| control[Control]
    path -->|route to follow| control
    control -->|tilt| board[Board]
```

### Locating the ball

Because the board moves, a given pixel does not always show the same spot in the maze.
The four magenta discs in the corners solve this: their real position is known, so
their position in the image is enough to work out how the board is tilted (`solvePnP`
in OpenCV). The ball's position can then be converted to millimeters on the board. A
Kalman filter smooths these measurements and also gives the ball's speed.

### Finding a path

The maze is divided into small 3 mm cells, and A* searches them for a route to the
target. The shortest route would hug the walls, and the ball would keep hitting them.
Going near a wall therefore costs more, which pulls the path back toward the middle of
the corridors.

### Guiding the ball

Tilting the board makes the ball accelerate, and leveling it does not stop the ball: it
keeps rolling. So the program looks at both the remaining distance and the current
speed, and starts braking before the ball gets there. This is a proportional-derivative
(PD) controller. It aims for a point slightly ahead of the ball on the path, and that
point waits at each turn to slow the ball down.

If the ball can no longer be seen, the board goes back to level until it reappears.

The simulator knows exactly where the ball is, but the program playing the game has no
access to that. Only a separate program uses it, to score the runs.

## Results

Here are two series of ten runs on the same maze, with the start shifted by a few
millimeters each time. In the second one, the images are damaged on purpose: noise,
blur, wrong colors and changing light.

| Metric | Goal | [Perfect images](docs/results/maze_seeds_0-9.csv) | [Degraded images](docs/results/maze_disturbed_seeds_0-9.csv) |
|---|---|---|---|
| Successful runs | 8 of 10 | 10 of 10 | 10 of 10 |
| Duration (simulated time) | under 60 s | 32.0 to 33.1 s | 33.2 to 35.5 s |
| Median error on the ball position | under 5 mm | 0.10 mm | 0.14 mm |

![Annotated view during a run with degraded images](docs/disturbance.jpg)

*A run with degraded images. A real camera would bring other problems, such as
reflections and lens distortion.*

### What about other mazes?

Solving the same maze ten times does not prove much if the settings were tuned for it.
A generator therefore picks the walls, the start and the target at random. On
[twenty different mazes](docs/results/random_mazes_0-19.csv), with the same settings,
the ball got there every time, in 24 to 41 s.

![Four random mazes, solved](docs/random_mazes.jpg)

*Four random mazes, once the ball has arrived.*

A few special cases were checked too: a maze with no solution (the board does not move), a
camera cut off for one second, and a simulation paused or restarted in the middle of a
run.

## Running it

You need Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. On Windows, everything runs in
WSL2.

```bash
cd tilt_maze_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch tilt_maze demo.launch.py level:=maze
ros2 launch tilt_maze demo.launch.py level:=random     # a new maze every time
```

Step-by-step installation, settings and how to reproduce the runs are covered in the
[workspace README](tilt_maze_ws/README.md), in French.
