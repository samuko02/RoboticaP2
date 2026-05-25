# diff_robot_urdf — Práctica 2: Navegación Autónoma con NAV2

Robot diferencial Tracer en Gazebo (Ignition) con NAV2, SLAM, LIDAR e IMU + EKF.

---

## Requisitos previos

Cada vez que abras una terminal nueva debes sourcear el entorno:

```bash
source /opt/ros/jazzy/setup.bash
source ~/curso_ros2/install/setup.bash
```

Si modificas cualquier fichero Python o de configuración, recompila antes:

```bash
cd ~/curso_ros2
colcon build --packages-select diff_robot_urdf --symlink-install
source install/setup.bash
```

---

## Modo 1 — Mapeo SLAM (crear un mapa nuevo)

Necesitas **2 terminales**.

### Terminal 1 — Lanzar simulación + SLAM + RViz

```bash
source /opt/ros/jazzy/setup.bash
source ~/curso_ros2/install/setup.bash
ros2 launch diff_robot_urdf mapping_sim.launch.py
```

Esto abre automáticamente:
- Gazebo con el mundo `tracer_classroom`
- SLAM Toolbox (construye el mapa en tiempo real)
- RViz (para visualizar el mapa)

Espera ~8 segundos hasta que aparezca RViz. En RViz añade:
1. Click **Add** → pestaña **By topic** → `/map` → **Map**
2. Click **Add** → pestaña **By topic** → `/scan` → **LaserScan**

### Terminal 2 — Mover el robot con teclado

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

> **Importante:** haz click en esta terminal antes de pulsar teclas.

| Tecla | Acción |
|-------|--------|
| `u` `i` `o` | Adelante izquierda / recto / derecha |
| `j` `k` `l` | Girar izquierda / parar / girar derecha |
| `m` `,` `.` | Atrás izquierda / recto / derecha |
| `q` / `z` | Aumentar / reducir velocidad |

Recorre **toda la sala despacio**. Verás el mapa construirse en RViz.

### Guardar el mapa (cuando esté completo)

En la **Terminal 2** (o una tercera), ejecuta:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/curso_ros2/diff_robot_urdf/maps/tracer_classroom_propio
```

Genera dos ficheros:
- `tracer_classroom_propio.pgm` — imagen del mapa
- `tracer_classroom_propio.yaml` — metadatos

---

## Modo 2 — Navegación autónoma con NAV2 + EKF

Necesitas **1 terminal** (todo se lanza automáticamente).

```bash
source /opt/ros/jazzy/setup.bash
source ~/curso_ros2/install/setup.bash
ros2 launch diff_robot_urdf nav2_ekf.launch.py
```

### Secuencia de arranque

| Tiempo | Qué arranca |
|--------|-------------|
| 0 s    | Gazebo + robot_state_publisher + spawn del robot + bridge |
| +5 s   | EKF (fusión IMU + odometría) → publica TF `odom→base_link` |
| +10 s  | NAV2 (AMCL + planificador + controlador) |
| +18 s  | RViz con mapa, costmaps y panel de navegación |

### Usar la navegación en RViz

1. **Inicializar posición** — botón `2D Pose Estimate` en la barra superior:
   - Haz click en el mapa donde está el robot
   - Arrastra en la dirección que mira
   - Las partículas AMCL (flechas rojas) deben concentrarse

2. **Enviar meta** — botón `2D Goal Pose`:
   - Haz click en cualquier zona libre del mapa
   - El robot planifica y navega solo

---

## Modo 3 — Solo simulación (sin navegación)

Necesitas **1 terminal**.

```bash
source /opt/ros/jazzy/setup.bash
source ~/curso_ros2/install/setup.bash
ros2 launch diff_robot_urdf sim.launch.py
```

---

## Diagnóstico rápido

```bash
# Ver todos los topics activos
ros2 topic list

# Verificar que el robot recibe comandos de velocidad
ros2 topic echo /cmd_vel

# Verificar odometría del EKF
ros2 topic echo /odometry/filtered

# Ver el árbol TF completo
ros2 run tf2_tools view_frames

# Estado del ciclo de vida de NAV2
ros2 lifecycle list
```

### Errores comunes

| Error | Causa | Solución |
|-------|-------|----------|
| `Package not found` | Workspace no sourceado | `source ~/curso_ros2/install/setup.bash` |
| Robot no se mueve | Terminal sin foco | Click en la terminal del teleop antes de pulsar teclas |
| AMCL no converge | Pose inicial incorrecta | Usar `2D Pose Estimate` en RViz |
| RViz vacío (sin mapa) | NAV2 aún cargando | Esperar 18-20 s desde el lanzamiento |
| TF error | EKF no arrancó | Esperar 5-10 s, comprobar `ros2 node list` |

---

## Estructura de ficheros relevantes

```
diff_robot_urdf/
├── launch/
│   ├── mapping_sim.launch.py        # Mapeo SLAM completo (Modo 1)
│   ├── nav2_ekf.launch.py           # Navegación con EKF (Modo 2)
│   ├── sim.launch.py                # Solo simulación (Modo 3)
│   └── nav2_tracer_classroom.launch.py  # Navegación sin EKF
├── config/
│   ├── ekf.yaml                     # Parámetros del filtro EKF
│   ├── nav2_tracer_params.yaml      # Parámetros completos de NAV2
│   ├── nav2_tracer_classroom.rviz   # Configuración de RViz
│   ├── ros_gz_bridge.yaml           # Bridge estándar
│   ├── ros_gz_bridge_ekf.yaml       # Bridge con IMU (para nav2_ekf)
│   └── mapper_params_online_async.yaml  # Parámetros SLAM Toolbox
├── maps/
│   └── tracer_classroom_from_sdf.yaml   # Mapa preexistente
├── urdf/
│   └── tracer_v1.xacro              # Robot con LIDAR + IMU
└── worlds/
    └── tracer_classroom.sdf         # Mundo Gazebo
```
