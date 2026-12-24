# Workspace tilt_maze

Installation, utilisation et réglages. Pour une présentation du projet, voir le
[README principal](../README.md) ; pour les idées derrière chaque algorithme,
[Comprendre le projet](../docs/comprendre.md).

Toutes les commandes se tapent dans un terminal **Ubuntu 24.04**, depuis
`tilt_maze_ws/`.

## Installation

1. Installer ROS 2 Jazzy en suivant la
   [procédure officielle](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
   (paquet `ros-jazzy-desktop`).
2. Installer Gazebo Harmonic, le pont et les outils de compilation :

   ```bash
   sudo apt install ros-jazzy-ros-gz python3-colcon-common-extensions python3-rosdep
   sudo rosdep init    # une seule fois ; l'erreur « already exists » est sans gravité
   rosdep update
   ```

3. Compiler et tester :

   ```bash
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install
   source install/setup.bash
   colcon test --packages-select tilt_maze
   colcon test-result --verbose
   ```

Dans chaque nouveau terminal, refaire les deux `source`.

### Sous Windows

Dans **PowerShell en administrateur** : `wsl --install -d Ubuntu-24.04`, puis
redémarrer. Tout le reste se fait dans le terminal Ubuntu ainsi créé. Garder le
dépôt dans le système de fichiers Linux (`~/`), pas dans `/mnt/c`, bien plus lent.

Vérifier ensuite le rendu de la caméra à part, avant d'accuser la vision :

```bash
ros2 launch tilt_maze demo.launch.py level:=open control:=false
```

La fenêtre Gazebo doit montrer le plateau, et dans un second terminal
`ros2 topic hz /camera/image_raw` doit afficher une fréquence. Si l'image est
noire ou si Gazebo s'arrête, forcer le rendu logiciel, plus lent mais plus sûr :
`export LIBGL_ALWAYS_SOFTWARE=1`.

## Lancer une démonstration

Un scénario à la fois ; `Ctrl+C` pour arrêter.

```bash
ros2 launch tilt_maze demo.launch.py level:=open
ros2 launch tilt_maze demo.launch.py level:=maze
ros2 launch tilt_maze demo.launch.py level:=blocked
ros2 launch tilt_maze demo.launch.py level:=random
ros2 launch tilt_maze demo.launch.py level:=maze gui:=false
```

| Argument | Défaut | Rôle |
|---|---|---|
| `level` | `maze` | `open`, `maze`, `blocked`, `random`, ou chemin d'un fichier `.yaml` |
| `gui` | `true` | Fenêtre Gazebo et vue de diagnostic. `false` : rendu EGL sans écran |
| `seed` | `-1` | Décale le départ de ±5 mm par axe ; `-1` : centre de la case. Avec `level:=random`, choisit aussi le labyrinthe ; `-1` : au hasard |
| `debug` | `true` | Publie la vue annotée `/maze/debug/image` |
| `control` | `true` | Lance vision, planification et commande |
| `evaluate` | `false` | Lance l'évaluateur, qui arrête la démo à la fin de l'essai |
| `report` | vide | CSV complété par l'évaluateur |
| `disturbance` | `false` | Ajoute bruit, flou et lumière variable aux images (`config/disturbance.yaml`) |
| `camera_outages` | vide | Coupures d'images `début:durée`, par exemple `8.0:0.5,14:1` |

Sans fenêtre, regarder la vue annotée avec
`ros2 run rqt_image_view rqt_image_view /maze/debug/image`.

## Diagnostiquer

| Question | Commande |
|---|---|
| Que fait le système ? | `ros2 topic echo --qos-durability transient_local /maze/status std_msgs/msg/String` |
| Les images arrivent-elles ? | `ros2 topic hz /camera/image_raw` |
| La bille est-elle vue ? | `ros2 topic echo /maze/ball --field pose.pose.position` |
| Le plateau obéit-il ? | `ros2 topic echo /joint_states --field position` |
| Que voit Gazebo ? | `gz topic -l` |

| Symptôme | Piste |
|---|---|
| Reste en `CALIBRATING`, puis `TIMEOUT` | Lire la cause dans `/maze/status` et les avertissements de `vision_node` |
| « il faut exactement quatre repères visibles » | Seuil `marker` dans `config/vision.yaml` |
| `LOST` répétés | Machine trop chargée ; essayer `debug:=false gui:=false` |
| `NO_PATH` inattendu | Regarder la zone interdite sur la vue ; `margin` dans `config/planner.yaml` |

## Changer de labyrinthe

### Au hasard

```bash
ros2 launch tilt_maze demo.launch.py level:=random            # un nouveau à chaque fois
ros2 launch tilt_maze demo.launch.py level:=random seed:=12   # toujours le même
```

La graine tirée est affichée au début du lancement, pour rejouer un essai.
`ros2 run tilt_maze generate_maze --seed 12` affiche la grille sans simulateur, et
`--output mon_niveau.yaml` l'enregistre.

### À la main

Copier `src/tilt_maze/config/levels/maze.yaml`, modifier la grille (8 lignes de
10 caractères, un `S`, un `G`, lignes entre guillemets), puis :

```bash
ros2 launch tilt_maze demo.launch.py level:=/chemin/absolu/mon_niveau.yaml
```

Aucun nœud n'est à modifier : la carte et la cible sont lues sur l'image.

## Régler les gains

Les réglages sont dans `config/`. Avec `--symlink-install`, il suffit de relancer.

1. **Vérifier la réponse du plateau.** Dans trois terminaux :

   ```bash
   ros2 launch tilt_maze demo.launch.py level:=open control:=false
   ros2 run ros_gz_bridge parameter_bridge --ros-args -r __node:=evaluation_bridge \
     -p config_file:=$PWD/src/tilt_maze/config/bridge_evaluation.yaml
   ros2 run tilt_maze step_response
   ```

   L'outil applique ±1° sur chaque axe et affiche le gain. Attendu : +7,0 en
   tangage et -7,0 en roulis. Un signe inversé se corrige avant tout le reste.
2. **Sur `open`, régler `kd` puis `kp`** dans `controller.yaml`. La bille oscille
   autour du chemin : augmenter `kd`. Elle traîne : augmenter `kp`. Un bon départ
   est `kd ≈ 2 √kp`.
3. **Passer à `maze`** et ajuster `lookahead`, qui fixe la vitesse de croisière
   (environ `kp × lookahead / kd`, soit 70 mm/s), puis `corner_lookahead`.
4. **N'activer `ki`** que si la bille s'arrête toujours à côté de la cible, du
   même côté.

## Reproduire la série d'essais

```bash
ros2 run tilt_maze run_trials
```

Dix essais de `maze`, graines 0 à 9, un monde neuf à chaque fois. Le tableau
s'affiche à la fin et le CSV est écrit dans `results/<date>/trials.csv`, à côté
des journaux. Options : `--level`, `--seeds 3 4`, `--output`, et `--disturbance`
pour rejouer la même série avec des images dégradées.

La réussite **mesurée** est calculée à partir des poses exactes de Gazebo : bille
à moins de 15 mm du centre et sous 20 mm/s pendant une seconde. Elle est
indépendante de la réussite **annoncée** par le contrôleur.

Pour changer de labyrinthe à chaque essai :

```bash
ros2 run tilt_maze run_trials --level random --seeds $(seq 0 19)
```

### Tests d'intégration

`colcon test` ne lance pas Gazebo. Pour vérifier `open`, `maze`, `blocked` et un
labyrinthe aléatoire dans le simulateur, caméra comprise (quelques minutes, sans fenêtre) :

```bash
TILT_MAZE_SIMULATION=1 python3 -m pytest -v src/tilt_maze/test/test_simulation.py
```

GitHub exécute aussi ces essais à chaque envoi de code.

## Organisation

```text
src/tilt_maze/
├── launch/demo.launch.py
├── config/            niveaux, dimensions, vision, planification, gains, ponts
├── tilt_maze/
│   ├── geometry.py perception.py tracking.py     vision
│   ├── planning.py control.py mission.py         décision, sans ROS
│   ├── *_node.py                                 nœuds ROS 2
│   ├── levels.py maze_generator.py world_generator.py   génération du monde
│   └── evaluation.py run_trials.py step_response.py   mesures
└── test/              tests sur images synthétiques, et essais dans Gazebo
```

| Topic | Type | Contenu |
|---|---|---|
| `/camera/image_raw`, `/camera/camera_info` | `Image`, `CameraInfo` | Caméra |
| `/joint_states` | `JointState` | Angles mesurés |
| `/maze/ball` | `Odometry` | Position et vitesse, uniquement sur mesure valide |
| `/maze/ball_missed` | `Header` | Date d'une image traitée sans mesure valide |
| `/maze/map`, `/maze/goal` | `OccupancyGrid`, `PointStamped` | Carte brute et cible, vues par la caméra |
| `/maze/path` | `Path` | Chemin, vide si aucun passage |
| `/maze/roll_cmd`, `/maze/pitch_cmd` | `Float64` | Consignes en radians |
| `/maze/status` | `String` | État et cause |
| `/maze/debug/image` | `Image` | Vue annotée |
| `/evaluation/*` | `TFMessage` | Poses exactes, seulement avec `evaluate:=true` |
