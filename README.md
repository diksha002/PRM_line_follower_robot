# PRM_line_follower_robot

# Suivi de Ligne GoPiGo — ROS 2

Système de suivi de ligne par vision pour le robot GoPiGo3 sous ROS 2. Le robot détecte une ligne colorée (blanche sur fond noir) via sa caméra embarquée, calcule une erreur de suivi, et se dirige le long de la ligne à l'aide d'un correcteur PID.

## Architecture

Le système est composé de cinq nœuds répartis dans deux packages, communiquant par topics :

```
v4l2_camera_node       image_binarizer       line_center_detector       gopigo_line_controller       gopigo_driver
  (caméra)              (binarisation)         (calcul erreur)            (PID)                       (moteurs)
     │                      │                       │                         │                           │
     │ /image_raw           │  /image_contour       │   /line_offset          │   /cmd_vel                │
     ├─────────────────────►├──────────────────────►├────────────────────────►├──────────────────────────►│
     │ sensor_msgs/Image    │  sensor_msgs/Image    │   std_msgs              │  geometry_msgs/Twist      │
```

- **v4l2_camera_node** — capture les images de la caméra Pi et les publie sur `/image_raw`.
- **image_binarizer** (`line_detection`) — souscrit à `/image_raw`, binarise l'image, détecte et dessine le plus grand contour, puis le publie sur `/image_contour`.
- **line_center_detector** (`line_detection`) — souscrit à `/image_contour`, calcule l'écart entre le centre de la ligne et le centre de la caméra, puis le publie sur `/line_offset`.
- **gopigo_line_controller** (`gopigo_driver`) — souscrit à `/line_offset`, applique un correcteur PID et publie une commande `Twist` sur `/cmd_vel`. La vitesse linéaire diminue proportionnellement lorsque la vitesse angulaire augmente, pour un virage en douceur.
- **gopigo_driver** (`gopigo_driver`) — souscrit à `/cmd_vel`, convertit les vitesses linéaire/angulaire en puissance moteur gauche/droite et pilote les moteurs du GoPiGo3 via `gopigo3.GoPiGo3()`.

## Prérequis

- **Matériel** : Robot GoPiGo3 avec caméra Pi
- **OS** : Ubuntu 24.04 (sur Raspberry Pi)
- **ROS 2** : Jazzy
- **Packages Python** : `rclpy`, `gopigo3`, `opencv-python`, `cv_bridge`
- **Packages ROS 2** : `v4l2_camera`, `geometry_msgs`, `std_msgs`, `sensor_msgs`

Installation des packages ROS 2 manquants :

```bash
sudo apt install ros-jazzy-v4l2-camera ros-jazzy-cv-bridge
```

## Compilation

```bash
# 1. Cloner le dépôt
git clone <url-du-depot>
 
# 2. Copier les deux packages dans le workspace
cp -r PRM_line_detector/line_detection ~/ros2_ws/src/
cp -r PRM_line_detector/gopigo_driver ~/ros2_ws/src/
 
# 3. Compiler les deux packages
cd ~/ros2_ws
colcon build
 
# 4. Sourcer le workspace
source install/setup.bash
```

## Points d'entrée (Entry Points)
 
Chaque package déclare ses nœuds exécutables dans le `setup.py` via `console_scripts`. C'est ce qui permet d'utiliser `ros2 run` :
 
**gopigo_driver/setup.py** :
```python
'console_scripts': [
    'gopigo_driver = gopigo_driver.gopigo_driver:main',
    'gopigo_line_controller = gopigo_driver.gopigo_line_controller: main',
],
```
 
**line_detection/setup.py** :
```python
'console_scripts': [
    'image_binarizer = line_detection.image_binarizer:main',
    'line_center_detector = line_detection.line_center_detector: main',
],
```

## Utilisation

Ouvrir six terminaux en se connectant en ssh à la raspberry pi. Dans chacun, sourcer ROS 2 et le workspace au préalable :

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

Puis lancer chaque nœud :

```bash
# Terminal 1 — Caméra
ros2 run v4l2_camera v4l2_camera_node

# Terminal 2 — Binarisation de l'image
ros2 run line_detection image_binarizer

# Terminal 3 — Détection du centre de la ligne (publication de l'erreur)
ros2 run line_detection line_center_detector

# Terminal 4 — RViz2 (visualisation)
rviz2

# Terminal 5 — Contrôleur PID
ros2 run gopigo_driver gopigo_line_controller

# Terminal 6 — Pilote moteur
ros2 run gopigo_driver gopigo_driver
```

Placer le robot sur la ligne : il commence à la suivre automatiquement. Appuyer sur `Ctrl+C` dans n'importe quel terminal pour arrêter le nœud correspondant ; le nœud driver réinitialise les moteurs à l'arrêt.

## Réglage des paramètres

Paramètres clés à ajuster dans le nœud contrôleur :

| Paramètre | Description | Valeur par défaut |
|-----------|-------------|-------------------|
| `Kp` | Gain proportionnel | 0.1 |
| `Ki` | Gain intégral | 0.0 |
| `Kd` | Gain dérivé | 0.0005 |
| `max_linear_speed` | Vitesse en ligne droite | 0.5 |
| `min_linear_speed` | Vitesse en virage serré | 0.3 |
| `max_angular` | Vitesse angulaire maximale | 0.1 |
| `max_angular_step` | Rampe par callback (lisse la direction) | 0.05 |
| `image_width` | Largeur de l'image en pixels | 320 |

Dans le nœud driver, `speed_scale` (par défaut 0.5) réduit uniformément la puissance moteur si le robot se déplace trop vite.

## Débogage

```bash
# Lister les nœuds actifs
ros2 node list

# Lister les topics actifs
ros2 topic list

# Surveiller l'erreur de suivi
ros2 topic echo /line_offset

# Surveiller les commandes de vitesse
ros2 topic echo /cmd_vel

# Visualiser l'image traitée
rviz2
```

## Structure du projet

```
ros2_ws/src/
├── line_detection/
│   ├── package.xml
│   ├── setup.py
│   ├── setup.cfg
│   └── line_detection/
│       ├── __init__.py
│       ├── image_binarizer.py          # Niveaux de gris + seuillage (OpenCV)
│       └── line_center_detector.py     # Centre de gravité + publication erreur
│
├── gopigo_driver/
│   ├── package.xml
│   ├── setup.py
│   ├── setup.cfg
│   └── gopigo_driver/
│       ├── __init__.py
│       ├── gopigo_line_controller.py   # Contrôleur PID
│       └── gopigo_driver.py            # Pilote moteur GoPiGo3
│
└── README.md
```
