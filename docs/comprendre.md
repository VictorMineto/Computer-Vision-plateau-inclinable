# Comprendre le projet

Ce document explique les idées derrière chaque étape, dans l'ordre où une image
devient un mouvement du plateau. Chaque partie renvoie au fichier concerné, dans
`tilt_maze_ws/src/tilt_maze/tilt_maze/`.

## 1. Le monde simulé : `world_generator.py`

Le plateau est porté par un **cardan** : le socle tient un cadre qui tourne
autour de X (roulis), et ce cadre tient le plateau qui tourne autour de Y
(tangage). Les deux axes se croisent au centre de la surface de jeu, donc ce
point ne bouge jamais. La vision s'en sert pour repérer une pose absurde.

Le monde est généré à partir d'un fichier de niveau. Seul le générateur (et
l'évaluateur, qui est un arbitre) lit ce fichier. `test_independence.py` vérifie
qu'aucun nœud de jeu ne l'importe, même indirectement.

## 2. Du pixel au plateau : `geometry.py`, `perception.py`

**Où est le plateau ?** On connaît la position réelle de quatre repères magenta
et leur position dans l'image. `solvePnP` cherche la rotation `R` et la
translation `t` qui expliquent ces quatre points : `P_cam = R P_board + t`. Le
calcul est refait à chaque image, car le plateau bouge.

**Où est la bille ?** Un pixel ne donne pas un point mais une droite : tout ce
qui se trouve derrière lui. Il faut une information de plus, la hauteur. Le
centre de la bille est à 12 mm du sol, le dessus des murs à 25 mm, la cible à
0 mm. On coupe donc la droite par le plan de la bonne hauteur. Oublier ces 12 mm
décale la bille de 4 mm au bord du plateau.

**Pourquoi un cercle englobant ?** Près d'un mur, une partie de la bille est
cachée. Le barycentre des pixels orange se décale alors, pas le plus petit
cercle qui les entoure.

**Et la vitesse ?** Dériver deux positions successives amplifie le bruit. Le
**filtre de Kalman** (`tracking.py`) prédit la position à partir de la vitesse
estimée, compare à la mesure, et corrige un peu les deux.

## 3. Trouver un chemin : `planning.py`

La carte est une grille de cellules de 3 mm. On calcule la distance de chaque
cellule au mur le plus proche, et on interdit celles à moins de 17 mm : 12 mm de
rayon et 5 mm de marge. La bille devient alors un simple point.

**A\*** explore d'abord les cellules dont le coût déjà parcouru, plus une
estimation du reste, est le plus faible. L'estimation ne dépasse jamais le coût
réel, ce qui garantit un chemin optimal. Un surcoût près des murs pousse le
tracé vers le milieu des couloirs.

La simplification remplace ensuite des dizaines de cellules par des segments, à
condition que toutes les cellules traversées soient autorisées.

## 4. Piloter : `control.py`

On ne commande pas la vitesse de la bille, seulement son **accélération**, par
l'angle du plateau. Pour une sphère pleine qui roule sans glisser :

```text
a = (5/7) g sin(θ) ≈ 7,0 θ
```

Le 5/7 vient de l'énergie qui part dans la rotation. Les échelons mesurés dans
Gazebo donnent 7,01 m/s² par radian, comme la théorie.

Le correcteur **proportionnel-dérivé** s'écrit `a = Kp (cible - p) - Kd v`. Le
premier terme agit comme un ressort vers le point visé. Le second freine : sans
lui, la bille oscillerait sans fin. C'est aussi pourquoi remettre le plateau à
plat n'arrête pas une bille lancée.

Le point visé avance 50 mm devant la bille. À un virage, il attend sur l'angle :
l'écart diminue, donc la vitesse aussi, et la bille ralentit d'elle-même.

## 5. Décider : `mission.py`

Une **machine à états** choisit quoi faire : `CALIBRATING`, `PLANNING`,
`TRACKING`, `BRAKING`, `SUCCESS`, et les cas d'échec `LOST`, `NO_PATH`,
`TIMEOUT`. Trois règles évitent les fausses réussites :

- une prédiction du filtre ne compte jamais comme une mesure ;
- la réussite exige une seconde de mesures qui se suivent, bille lente ;
- un chemin calculé avant une perte de la bille est refusé, grâce à sa date.

Tout ce code ignore ROS. Les tests lui donnent directement l'heure et les
mesures, ce qui rend une minute de mission vérifiable en quelques millisecondes.

## 6. Relier le tout avec ROS 2 : `*_node.py`

Chaque nœud est un programme séparé qui publie et reçoit des messages. Deux
notions comptent ici.

- **Le temps simulé.** Gazebo publie l'horloge. En pause, elle s'arrête et tous
  les chronomètres avec elle.
- **La qualité de service (QoS).** La carte et le chemin sont conservés pour les
  abonnés tardifs. La position de la bille est au contraire envoyée sans garantie
  de livraison : attendre un message perdu serait pire que de le sauter.

## 7. Mettre la vision à l'épreuve : `disturbance.py`

Une image simulée est trop propre : une couleur y a toujours la même valeur. Le
mode `disturbance:=true` ajoute ce qu'une vraie caméra subirait, dans l'ordre
physique : une lumière inégale qui varie dans le temps et une dominante de
couleur, puis le flou de l'objectif, puis le bruit du capteur.

La vision résiste grâce au format **HSV**, qui sépare la teinte de la luminosité.
Quand la lumière baisse, l'orange reste orange : seule sa valeur diminue. Les
formes comptent aussi, car un pixel bruité isolé n'a ni la taille ni la rondeur
de la bille.

## 8. Des labyrinthes jamais vus : `maze_generator.py`

Réussir dix fois le même labyrinthe prouve la régularité, pas la capacité à
s'adapter : les réglages pourraient convenir à ce seul parcours. Le générateur
change donc les murs, le départ et la cible.

**Creuser.** On part d'un bloc plein et on avance case par case dans une direction
tirée au hasard, en revenant sur ses pas quand on est bloqué. C'est un **parcours en
profondeur**. Une case n'est ouverte que si elle touche une seule case déjà ouverte :
les couloirs ne se rejoignent jamais, et tout reste relié. On obtient un arbre, où
un seul chemin mène à chaque case.

**Ouvrir des boucles.** Dans un arbre, le planificateur n'a rien à choisir. On
ouvre donc jusqu'à trois murs entre deux couloirs, pour créer des chemins
concurrents. A* doit alors trouver le meilleur.

**Placer la cible.** Un **parcours en largeur** donne la distance de chaque case au
départ. La cible est la plus lointaine, entre 18 et 34 déplacements : assez pour que
l'essai soit intéressant, pas trop pour tenir dans la minute accordée.

**Rejouer.** Un générateur pseudo-aléatoire donne toujours la même suite pour une
même **graine**. Un échec sur le labyrinthe 12 peut donc être rejoué à l'identique.

La vision et la commande ignorent tout cela : `test_independence.py` interdit aux
nœuds d'importer le générateur.

## Défauts rencontrés et corrigés

| Symptôme | Cause | Correction |
|---|---|---|
| Pose fausse de 1° sur un plateau à plat | L'algorithme IPPE d'OpenCV est mal conditionné en vue frontale | Raffinement par moindres carrés, avec la vue frontale comme départ supplémentaire |
| Erreur constante d'un demi-pixel | Gazebo et OpenCV ne placent pas l'origine de l'image au même endroit | Centre optique décalé de 0,5 pixel (`ros_utils.py`) |
| Pose rejetée quand les deux axes sont en butée | Le seuil ignorait que deux inclinaisons de 6° en font 8,5 | Seuil multiplié par √2 |
| Images perdues entre les nœuds, suivi parfois coupé une seconde | Mémoire partagée de Fast DDS trop petite pour une image de 2,3 Mo, et réglage ignoré à cause d'un nom de variable propre à une autre version | `config/fastdds.xml`, chargé par `FASTRTPS_DEFAULT_PROFILES_FILE` ; le test exige plus de 95 % d'images valides |
| Bille déclarée perdue alors qu'elle est vue | Un message perdu retenait les suivants jusqu'à 0,5 s | Livraison sans garantie pour la position |
| Bille arrêtée dans la cible, mais réussite tardive ou jamais déclarée | Une image sautée par une machine lente comptait comme une perte de vue | La vision signale les images sans mesure valide ; une image sautée est tolérée |
| Bille qui roule au repos | Son poids penchait le plateau de 0,05° | Terme intégral dans l'asservissement des axes |
