# Labyrinthe à plateau inclinable piloté par vision

[![tests](https://github.com/VictorMineto/Computer-Vision-plateau-inclinable/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/VictorMineto/Computer-Vision-plateau-inclinable/actions/workflows/tests.yml)
 · Français · [English](README.en.md)

C'est le jeu du labyrinthe en bois, avec sa bille et son plateau qui s'incline sur
deux axes, sauf que c'est un programme qui joue. Pour se repérer, il n'a qu'une
caméra placée au-dessus du plateau.

Tout est simulé dans Gazebo Harmonic. Le code est en Python, avec ROS 2 Jazzy et
OpenCV.

![Vue annotée d'un essai complet, accélérée](docs/demo.gif)

*Un essai complet, accéléré environ trois fois. Le chemin prévu est en pointillé, le
trajet réel de la bille en orange.*

![Le plateau dans Gazebo : murs bleus, bille orange, cible verte](docs/gazebo.png)

*Le même labyrinthe dans Gazebo.*

## Fonctionnement

La caméra filme le plateau 30 fois par seconde. Sur les premières images, le
programme repère les murs et la cible, puis cherche un chemin. Ensuite, à chaque
image, il regarde où se trouve la bille et corrige l'inclinaison du plateau.

```mermaid
flowchart TD
    camera[Caméra] --> vision[Vision]
    vision -->|murs et cible| chemin[Recherche du chemin]
    vision -->|position de la bille| commande[Commande]
    chemin -->|trajet à suivre| commande
    commande -->|inclinaison| plateau[Plateau]
```

### Repérer la bille

Comme le plateau bouge, un même pixel ne correspond pas toujours au même endroit du
labyrinthe. Les quatre disques magenta placés aux coins règlent ce problème : on
connaît leur position réelle, donc leur position dans l'image suffit à calculer
l'inclinaison du plateau (`solvePnP` dans OpenCV). On peut alors convertir la
position de la bille en millimètres sur le plateau. Un filtre de Kalman lisse ces
mesures et donne aussi la vitesse de la bille.

### Trouver un chemin

Le labyrinthe est découpé en petites cases de 3 mm, dans lesquelles l'algo A*
cherche un trajet jusqu'à la cible. Le trajet le plus court raserait les murs, et la
bille s'y cognerait. Passer près d'un mur coûte donc plus cher, ce qui ramène le
chemin vers le milieu des couloirs.

### Guider la bille

Incliner le plateau fait accélérer la bille, et la remettre à plat ne l'arrête pas :
elle continue sur sa lancée. Le programme regarde donc à la fois la distance qui
reste et la vitesse actuelle, pour commencer à freiner avant d'arriver. C'est un
correcteur proportionnel-dérivé (PD). Il vise un point situé un peu devant la bille
sur le chemin, et ce point attend la bille dans les virages pour la faire ralentir.

Si la bille n'est plus visible, le plateau revient à plat jusqu'à ce qu'elle
réapparaisse.

Le simulateur connaît la position exacte de la bille, mais le programme qui joue n'y
a pas accès. Elle sert seulement à un autre programme, qui note les essais.

## Résultats

Voici deux séries de dix essais sur le même labyrinthe, avec un départ décalé de
quelques millimètres à chaque fois. Dans la deuxième, les images sont abîmées exprès :
bruit, flou, couleurs faussées et lumière qui varie.

| Mesure | Objectif | [Images parfaites](docs/results/maze_seeds_0-9.csv) | [Images dégradées](docs/results/maze_disturbed_seeds_0-9.csv) |
|---|---|---|---|
| Essais réussis | 8 sur 10 | 10 sur 10 | 10 sur 10 |
| Durée (temps simulé) | moins de 60 s | 32,0 à 33,1 s | 33,2 à 35,5 s |
| Erreur médiane sur la position de la bille | moins de 5 mm | 0,10 mm | 0,14 mm |

![Vue annotée pendant un essai avec images dégradées](docs/disturbance.jpg)

*Un essai avec des images dégradées. Une vraie caméra poserait d'autres problèmes, comme
les reflets ou la distorsion de l'objectif.*

### Et sur d'autres labyrinthes ?

Réussir dix fois le même parcours ne prouve pas grand-chose si les réglages ont été
faits pour lui. Un générateur tire donc au hasard les murs, le départ et la cible.
Sur [vingt labyrinthes différents](docs/results/random_mazes_0-19.csv), avec les mêmes
réglages, la bille est arrivée à chaque fois, en 24 à 41 s.

![Quatre labyrinthes aléatoires résolus](docs/random_mazes.jpg)

*Quatre labyrinthes tirés au hasard, une fois la bille arrivée.*

Quelques cas particuliers ont aussi été vérifiés : un labyrinthe sans solution (le
plateau ne bouge pas), une caméra coupée pendant une seconde, et une simulation mise
en pause ou redémarrée en plein essai.

## Lancer le projet

Il faut Ubuntu 24.04, ROS 2 Jazzy et Gazebo Harmonic. Sous Windows, tout fonctionne
dans WSL2.

```bash
cd tilt_maze_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch tilt_maze demo.launch.py level:=maze
ros2 launch tilt_maze demo.launch.py level:=random     # un nouveau labyrinthe à chaque fois
```

L'installation pas à pas, les réglages et la façon de refaire les essais sont expliqués
dans le [README du workspace](tilt_maze_ws/README.md).
