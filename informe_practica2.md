# Informe Técnico — Práctica 2: Navegación Autónoma con NAV2

**Asignatura:** Robótica Inteligente  
**Plataforma:** ROS 2 Jazzy · Ignition Gazebo · WSL2 Ubuntu 24.04  
**Robot:** Tracer (diferencial, 4 ruedas + 4 ruedas de apoyo)

---

## 1. Objetivo

Implementar un sistema completo de navegación autónoma sobre el robot diferencial Tracer en simulación Gazebo, integrando:

- Sensor LiDAR (escáner láser 2D, 720 puntos, 360°)
- Sensor IMU (unidad de medida inercial)
- Filtro EKF para fusión sensorial
- SLAM Toolbox para construcción de mapas
- NAV2 (AMCL + planificador + controlador) para navegación autónoma

---

## 2. Arquitectura del sistema

### 2.1 Cadena TF

```
map ←[AMCL]← odom ←[EKF]← base_link ←[RSP estático]← lidar_link
                                                       └── imu_link
```

- **RSP** (robot_state_publisher) publica las TF estáticas de los joints fijos
- **EKF** publica la TF dinámica `odom → base_link` fusionando odometría e IMU
- **AMCL** publica la TF `map → odom` para la localización global

### 2.2 Flujo de datos

```
Gazebo DiffDrive → /model/tracer/odometry → bridge → /odom → EKF ┐
Gazebo IMU       → /imu                  → bridge → /imu  → EKF ┘→ /odometry/filtered + TF odom→base_link
Gazebo LiDAR     → /scan                 → bridge → /scan → AMCL + costmaps + SLAM
```

---

## 3. Implementación

### 3.1 Sensor IMU (`urdf/tracer_v1.xacro`)

Se añadió el link `imu_link` con joint fijo anclado al centro del chasis (`xyz="0.0 0.0 0.10"`), y el plugin Gazebo de sensor IMU:

- Frecuencia de actualización: **100 Hz**
- Topic Gazebo: `/imu`
- Ruido gaussiano configurado: `stddev=2e-4` (velocidad angular), `stddev=1.7e-2` (aceleración lineal)
- Frame ID: `imu_link`

### 3.2 Plugin IMU en el mundo (`worlds/tracer_classroom.sdf`)

Se registró el sistema de simulación de IMU en Ignition Gazebo:

```xml
<plugin filename="ignition-gazebo-imu-system"
        name="ignition::gazebo::systems::Imu"/>
```

### 3.3 Bridge ROS ↔ Gazebo (`config/ros_gz_bridge_ekf.yaml`)

Se creó un fichero de bridge específico para la configuración con EKF. La diferencia respecto al bridge estándar es la **ausencia del bridge `/tf`**: el plugin DiffDrive publica TF en Gazebo, pero el EKF debe ser el único que publique `odom→base_link` en ROS. Incluir ambos generaría conflicto en la cadena TF.

Tópicos bridgeados: `/clock`, `/cmd_vel`, `/odom`, `/scan`, `/imu`.

### 3.4 Filtro EKF (`config/ekf.yaml`)

Configuración del nodo `ekf_filter_node` (paquete `robot_localization`):

| Parámetro | Valor |
|-----------|-------|
| `world_frame` | `odom` |
| `two_d_mode` | `true` |
| `publish_transform` | `true` |
| Fuente 1 (`odom0`) | `/odom` — posición XY + yaw + velocidades |
| Fuente 2 (`imu0`) | `/imu` — orientación RPY + velocidades angulares |
| `imu0_remove_gravitational_acceleration` | `true` |

El EKF actúa como única fuente de la TF `odom→base_link`, eliminando la dependencia directa de la odometría de ruedas.

### 3.5 Parámetros NAV2 (`config/nav2_tracer_params.yaml`)

Stack completo configurado:

| Componente | Plugin |
|------------|--------|
| Localizador | AMCL — `nav2_amcl::DifferentialMotionModel` |
| Planificador global | NavFn (`NavfnPlanner`) — basado en Dijkstra/A* |
| Controlador local | MPPI (`MPPIController`) |
| Costmap global | `static_layer` + `obstacle_layer` + `inflation_layer` |
| Costmap local | `obstacle_layer` + `voxel_layer` + `inflation_layer` |

Parámetro añadido para inicialización automática de AMCL:

```yaml
set_initial_pose: true
initial_pose_x: 0.0
initial_pose_y: 0.0
initial_pose_yaw: 0.0
```

### 3.6 Mapas y Costmaps

El mapa estático se representa como occupancy grid con resolución de 0.05 m/celda. Cada celda toma valores:
- **0** = libre (blanco en RViz)
- **100** = ocupado/pared (negro en RViz)
- **-1** = desconocido (gris en RViz)

El **costmap global** utiliza el mapa estático como base e infla los obstáculos con un radio de inflación configurado. El **costmap local** se actualiza en tiempo real con los datos del LiDAR, permitiendo detectar obstáculos no presentes en el mapa estático.

La función de inflación exponencial garantiza que el planificador mantenga distancia de seguridad:

```
c(d) = c_max · e^(-λ·d)
```

### 3.7 Planificador y Controlador

El **planificador global NavFn** resuelve el problema de camino mínimo mediante Dijkstra sobre el costmap global, generando una trayectoria desde la posición actual hasta el goal. Es adecuado para robots diferenciales simples.

El **controlador local MPPI** (Model Predictive Path Integral) genera comandos de velocidad siguiendo la trayectoria global y evitando obstáculos detectados por el costmap local. MPPI muestrea múltiples trayectorias candidatas y selecciona la de menor coste.

### 3.8 Launch de navegación (`launch/nav2_ekf.launch.py`)

Lanzador único con delays escalonados para garantizar el orden correcto de inicialización:

| t (s) | Componente |
|-------|------------|
| 0 | Gazebo + robot_state_publisher + joint_state_publisher + spawn + bridge |
| +5 | EKF (espera a que Gazebo publique sensores) |
| +10 | NAV2 bringup completo |
| +18 | RViz2 |

### 3.9 Launch de mapeo SLAM (`launch/mapping_sim.launch.py`)

Lanzador autónomo para la fase de construcción de mapa:

| t (s) | Componente |
|-------|------------|
| 0 | Gazebo + RSP + JSP + spawn + bridge estándar (con TF) |
| +5 | SLAM Toolbox (online_async) |
| +8 | RViz2 con config de mapeo |

---

## 4. Resultados

### 4.1 Mapeo SLAM

Se construyó el mapa del aula `tracer_classroom` mediante teleoperación manual con `teleop_twist_keyboard`. El proceso de mapeo requiere velocidad reducida (≤ 0.5 m/s) para garantizar la coherencia entre escaneos consecutivos del LiDAR a 5 Hz.

El mapa resultante captura correctamente:
- Perímetro de la sala (paredes exteriores)
- Obstáculos interiores (mesas y sillas del aula)

El mapa se guardó en `maps/tracer_classroom_propio.yaml` + `.pgm`.

### 4.2 Navegación autónoma

Con el mapa preexistente (`tracer_classroom_from_sdf.yaml`) se validó la navegación completa:

- AMCL inicializó la localización automáticamente en `(0.0, 0.0, yaw=0.0)` gracias al parámetro `set_initial_pose`
- Se envió un goal a la posición `(-1.68, -0.65)` desde RViz mediante el tool **Nav2 Goal**
- Resultado confirmado en logs:

```
[controller_server]: Reached the goal!
[bt_navigator]: Goal succeeded
```

---

## 5. Métricas de evaluación

Las siguientes métricas se extraen de los logs de ejecución (sección 9 de la práctica):

### 5.1 Tiempo hasta convergencia AMCL

Con `set_initial_pose: true`, AMCL inicializa la pose en el arranque del nodo. La TF `map→odom` quedó disponible a los **~13 segundos de tiempo de simulación** desde el inicio de Gazebo (confirmado en logs: `Setting pose (12.980000): -0.034 -0.034 -2.196`).

### 5.2 Tiempo de navegación al goal

| Métrica | Valor |
|---------|-------|
| Posición inicial (AMCL) | (-0.034, -0.034) m |
| Posición goal | (-1.68, -0.65) m |
| Distancia euclidiana | ~1.84 m |
| Tiempo de ejecución del controlador | ~61 segundos |
| Recuperaciones necesarias | 0 |
| Resultado | Goal succeeded |

### 5.3 Error medio de posición

Se capturó la pose estimada por AMCL en t=18 s de simulación (fase inicial de localización):

```
Posición AMCL:  x = -0.780 m,  y = -1.009 m,  yaw ≈ -2.08 rad
Incertidumbre:  σ_x = 0.79 m,  σ_y = 0.93 m,  σ_yaw = 0.89 rad
```

La incertidumbre elevada en t=18 s es esperada: AMCL acaba de dispersar las partículas iniciales y aún no ha convergido. La covarianza decrece conforme el robot se mueve y el LiDAR produce observaciones consistentes con el mapa.

El ground truth simultáneo (`/model/tracer/pose`) no pudo obtenerse en la misma sesión de simulación, por lo que no se calcula el error euclidiano absoluto. Para medirlo en una ejecución futura:

```bash
# En dos terminales simultáneas con Gazebo y NAV2 activos:
ros2 topic echo /amcl_pose --once
ros2 topic echo /model/tracer/pose --once
# Error = sqrt((x_amcl - x_gz)^2 + (y_amcl - y_gz)^2)
```

### 5.4 Desviación en seguimiento de trayectoria

El controlador MPPI actualizó la trayectoria continuamente (`Passing new path to controller` a ~1 Hz). Se observaron puntuales pérdidas de la frecuencia de control objetivo (20 Hz) atribuibles a la carga computacional de WSL2, sin impacto en el resultado final de navegación.

---

## 6. Adaptaciones fuera de las directrices de la práctica

Las siguientes modificaciones no estaban descritas explícitamente en el enunciado y fueron realizadas por necesidades técnicas del entorno:

| Modificación | Motivo |
|---|---|
| LiDAR: `update_rate` reducido de 10 Hz a **5 Hz** | Rendimiento en WSL2 |
| LiDAR: `visualize=false` | Reducción de carga gráfica en WSL2 |
| Argumento `headless` en launchers (default=`true`) | Gazebo sin GUI es más estable en WSL2 |
| Clase RViz `nav2_rviz_plugins/Nav2Panel` → `nav2_rviz_plugins/Navigation 2` | Renombrado del plugin en ROS 2 Jazzy |
| Clase RViz `nav2_rviz_plugins/MapDisplay` → `rviz_default_plugins/Map` | Plugin NAV2 no cargaba en Jazzy |
| Tool RViz `rviz_default_plugins/SetGoalPose` → `nav2_rviz_plugins/GoalTool` | Renombrado del tool en Jazzy |
| Creación de `config/mapping.rviz` | Config específica para mapeo con `Fixed Frame: odom` para evitar errores antes de que SLAM publique `map→odom` |
| `set_initial_pose: true` en AMCL | En Jazzy, AMCL no publica `map→odom` sin pose inicial, lo que provoca timeout en los costmaps |

---

## 7. Estructura de ficheros

```
diff_robot_urdf/
├── launch/
│   ├── mapping_sim.launch.py        # Mapeo SLAM autónomo
│   └── nav2_ekf.launch.py           # Navegación autónoma con EKF
├── config/
│   ├── ekf.yaml                     # Parámetros EKF (robot_localization)
│   ├── nav2_tracer_params.yaml      # Parámetros completos NAV2
│   ├── ros_gz_bridge_ekf.yaml       # Bridge ROS↔Gazebo con IMU, sin TF
│   ├── nav2_tracer_classroom.rviz   # RViz para navegación
│   └── mapping.rviz                 # RViz para mapeo
├── maps/
│   ├── tracer_classroom_from_sdf.yaml   # Mapa de referencia (preexistente)
│   └── tracer_classroom_propio.yaml     # Mapa generado con SLAM
└── urdf/
    └── tracer_v1.xacro              # Robot con LiDAR + IMU integrados
```

---

## 8. Conclusiones

Se ha implementado con éxito el sistema completo de navegación autónoma sobre el robot Tracer en simulación Gazebo. La integración de LIDAR + IMU mediante filtro EKF mejora la estimación del estado respecto a usar únicamente la odometría de ruedas. AMCL proporciona localización global probabilística que corrige la deriva acumulada del EKF. El stack NAV2 con planificador NavFn y controlador MPPI demostró ser capaz de alcanzar goals en el entorno simulado sin colisiones ni recuperaciones.

La principal limitación observada es el rendimiento en WSL2, que obliga a reducir frecuencias de sensores y usar Gazebo en modo headless para mantener la simulación estable.
