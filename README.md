# Labyrinthe à plateau inclinable piloté par vision

[![tests](https://github.com/VictorMineto/Computer-Vision-plateau-inclinable/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/VictorMineto/Computer-Vision-plateau-inclinable/actions/workflows/tests.yml)
 · Français · [English](README.en.md)

Une caméra regarde un labyrinthe posé sur un plateau à deux axes. À partir des
seules images, le système repère les murs, suit la bille, calcule un chemin et
incline le plateau pour amener la bille dans la cible, où il l'immobilise.

Projet entièrement simulé : ROS 2 Jazzy, Gazebo Harmonic, OpenCV, Python.

![Vue annotée d'un essai complet, accélérée](docs/demo.gif)

*Vue produite par le système, accélérée environ trois fois. En pointillé, le
chemin prévu ; en orange, le trajet observé ; en rouge, le point visé.*

![Le plateau dans Gazebo : murs bleus, bille orange, cible verte](docs/gazebo.png)

*Le même labyrinthe dans Gazebo. Les quatre disques magenta servent de repères à
la caméra, placée à la verticale.*

## Fonctionnement

```text
Caméra ──► vision ──► carte + cible ──► planificateur ──► chemin
              │                                             │
              └──────► position + vitesse ────────────► contrôleur
                                                            │
Plateau ◄──────────── angles de roulis et de tangage ───────┘
```

- **Vision.** Quatre repères donnent la pose 3D du plateau à chaque image
  (`solvePnP`). Chaque pixel est ramené sur le plateau à la bonne hauteur, puis un
  filtre de Kalman estime la vitesse de la bille.
- **Planification.** Algo A* sur une grille de 3 mm, avec marge de sécurité autour des
  murs et simplification qui ne coupe jamais un obstacle.
- **Commande.** Correcteur proportionnel-dérivé fondé sur le modèle d'une sphère
  qui roule, `a = 5/7 g θ`, avec ralentissement avant les virages.
- **Sûreté.** Une machine à états ramène le plateau à plat si la bille n'est plus
  vue, si aucun chemin n'existe ou si le temps est écoulé.

La caméra est la seule source de localisation. Un évaluateur séparé lit les
positions exactes du simulateur pour noter les essais, sans rien renvoyer au
contrôleur.

## Résultats

Deux séries de dix essais de `maze` dans Gazebo, avec les mêmes gains et un départ
décalé jusqu'à 5 mm par axe. La seconde dégrade chaque image : bruit, flou,
dominante de couleur, lumière inégale et variable.

| Mesure | Objectif | [Images parfaites](docs/results/maze_seeds_0-9.csv) | [Images dégradées](docs/results/maze_disturbed_seeds_0-9.csv) |
|---|---|---|---|
| Réussites, mesurées par l'évaluateur | 8 sur 10 | 10 sur 10 | 10 sur 10 |
| Durée simulée | moins de 60 s | 32,0 à 33,1 s | 33,2 à 35,5 s |
| Erreur médiane de localisation | moins de 5 mm | 0,1 mm | 0,15 mm |

![Vue annotée pendant un essai avec images dégradées](docs/disturbance.jpg)

*Un essai avec images dégradées. Ces défauts restent simulés : un montage réel
ajouterait des reflets, de la distorsion et des erreurs de fabrication.*

### Labyrinthes jamais vus

Pour vérifier que le système ne réussit pas seulement sur un parcours connu, un
générateur produit des labyrinthes au hasard : murs, départ et cible changent à
chaque graine. Sur [vingt labyrinthes différents](docs/results/random_mazes_0-19.csv),
sans modifier un seul réglage, la bille a atteint la cible **20 fois sur 20**, en 24
à 41 s simulées.

![Quatre labyrinthes aléatoires résolus](docs/random_mazes.jpg)

*Quatre de ces essais, à l'arrivée. En orange, le trajet observé de la bille.*

Autres scénarios vérifiés dans Gazebo : impasse reconnue sans bouger le plateau,
reprise après des coupures d'images de 0,5 s et 1 s, pause, redémarrage de la
simulation, cible déplacée sans modifier le code.

## Démarrer

Sous Ubuntu 24.04 avec ROS 2 Jazzy, Gazebo Harmonic et les dépendances installés :

```bash
cd tilt_maze_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch tilt_maze demo.launch.py level:=maze
ros2 launch tilt_maze demo.launch.py level:=random     # un nouveau labyrinthe à chaque fois
```

L'installation complète, y compris sous Windows avec WSL2, les réglages et la
reproduction des essais sont dans le [README du workspace](tilt_maze_ws/README.md).
