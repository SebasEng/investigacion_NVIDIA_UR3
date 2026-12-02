# Evidencias y Resultados Técnicos — Estado Operativo del Sistema UR3 + Hand-E (Otoño 2026)

**Proyecto:** *Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac*  
**Institución:** Universidad Iberoamericana Ciudad de México (IBERO) — DEII / IMSC  
**Fecha de auditoría técnica:** Diciembre 2026  
**Propósito:** Documento técnico base (Etapa A) con el inventario verificado de la arquitectura operativa actual, módulos de software, evidencias de ejecución y guía reproducible paso a paso para consolidar el Reporte Final de Resultados Otoño 2026.

---

## 1. Entorno de Cómputo y Software Operativo Actual

El sistema opera de forma nativa en Windows 11 integrando **NVIDIA Isaac Sim 6.2** y **ROS 2 Humble Desktop** en el mismo equipo de cómputo de alto rendimiento:

| Componente | Especificación Verificada |
| :--- | :--- |
| **Sistema Operativo** | Windows 11 Education (Versión 25H2, Build 26200) |
| **Procesador (CPU)** | Intel(R) Xeon(R) 6710E (24 núcleos / 24 hilos) |
| **Memoria RAM** | 128 GB (131,071 MB) |
| **GPU / Driver / CUDA** | NVIDIA RTX Pro 6000 Blackwell (49 GB VRAM) / Driver `596.86` / CUDA `13.2` |
| **Simulador** | NVIDIA Isaac Sim `6.2.0-rc.14+release.52805.02189a84.gl` (`E:\isaacsim`) |
| **Middleware ROS 2** | ROS 2 `humble` Desktop (RoboStack vía Pixi, `pixi.toml` / `pixi.lock`) |
| **RMW / Transporte DDS** | `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` |
| **Extensiones Isaac Sim** | `isaacsim.ros2.bridge-5.1.4`, `isaacsim.ros2.core-1.11.2`, `ur3.ros2.bridge_compat-1.0.0` |

> **Nota sobre el transporte DDS:** Al ejecutarse Isaac Sim 6.2 (bibliotecas internas de ROS 2 Humble en `E:\isaacsim\exts\isaacsim.ros2.core\humble\lib`) y el entorno ROS 2 Humble (Pixi/RoboStack) en el mismo sistema Windows, se establece explícitamente `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` en ambos procesos. Esto evita incompatibilidades de memoria compartida (SHM) entre compilaciones distintas de FastDDS y garantiza entrega determinista de mensajes por loopback UDPv4.

---

## 2. Estructura Actual del Repositorio y Escenas USD

### 2.1 Estructura principal del repositorio (`investigacion_NVIDIA_UR3`)
* `abrir_isaac_ros2.bat`: Lanzador configurado de Isaac Sim 6.2 con variables de entorno ROS 2 Humble (`UDPv4`) y carga automática de `isaacsim.ros2.bridge` + `ur3.ros2.bridge_compat`.
* `abrir_ros2.bat`: Lanzador de la consola ROS 2 Humble (`pixi shell`) con el workspace `ros2_ws` activado automáticamente.
* `pixi.toml` y `pixi.lock`: Manifiesto reproducible del entorno ROS 2 Humble Desktop + `colcon-common-extensions` + `numpy` + tareas de compilación (`pixi run build-ws`).
* `isaac_exts/ur3.ros2.bridge_compat/`: Extensión local de Omniverse Kit que recibe `/joint_command` y aplica trayectorias suaves limitadas en velocidad sobre las 6 articulaciones revolutas del UR3 vía `UsdPhysics.DriveAPI`.
* `ros2_ws/src/ur3_control_system/`: Paquete ROS 2 (`ament_python`) con controladores articulares, solver analítico de cinemática inversa (IK), orquestador sincronizado de Pick & Place, planeador cartesiano `MoveL`, telemetría a 50 Hz y archivos `launch`.
* `escenas_usd/`: Respaldo de escenas USD del proyecto (`UR3_GRIPPER_V13.usd`, `modelo_ejemplo_bueno.usd`, `HERNY/`, `VERSIONES_SEBAS/`).
* `codigos_prueba/`: Scripts auxiliares para pruebas directas en Isaac Sim (`publisher_ur3_isaac.py`, `telemetria_ur3_realtime.py`, `stream_isaac_directo.py`, `bridge_ur3_isaac62.py`).
* `wsl_scripts/`: Scripts Python de monitoreo y telemetría ROS 2 (`monitor_ur3.py`, `receptor_preciso.py`, `stream_alta_frecuencia.py`, `stream_historico_ur3.py`, `stream_isaac_directo.py`).
* `docs/`: Documentación técnica (`Manual.pdf`, `manual.txt`, `comandos.txt`, `contexto_avances_UR3_HandE_Isaac.md`, `EVIDENCIAS_Y_RESULTADOS_TECNICOS.md`).

### 2.2 Escenas autocontenidas (*Collected Assets*) en la estación de trabajo
En `Desktop\` se encuentran empaquetadas mediante *Collect Asset* (con texturas y mallas relativas para evitar referencias rotas):
* `Desktop\Collected_UR3_GRIPPER_V13\` → **Escena maestra validada** (`UR3_GRIPPER_V13.usd`) con el manipulador UR3, efector final Robotiq Hand-E, cubo objetivo, Surface Gripper y Action Graph ROS 2.
* `Desktop\Collected_UR3_Hand-E_twin_HERNY\` → Variante gemelo digital Hand-E.
* `Desktop\Collected_modelo_ejemplo_bueno\` → Escena base de referencia.

---

## 3. Arquitectura Operativa Actual del Sistema

```mermaid
flowchart LR
    subgraph ROS2["ROS 2 Humble (Pixi / RoboStack)"]
        RP["ur3_routine_pick<br/>(Orquestador Pick & Place<br/>lazo cerrado)"]
        IK["ur3_ik_node<br/>(Solver IK Analítico D-H<br/>d6 = 0.1650 m)"]
        JC["ur3_joint_controller<br/>(Grados -> Radianes)"]
        RP -- "/ur3/target_pose<br/>(PoseStamped)" --> IK
        IK -- "/ur3/target_angles_deg<br/>(Float64MultiArray)" --> JC
        RP -- "/ur3/target_angles_deg<br/>(Home 0°)" --> JC
    end

    subgraph ISAAC["NVIDIA Isaac Sim 6.2 (PhysX + USD)"]
        EXT["Extensión ur3.ros2.bridge_compat<br/>(UsdPhysics.DriveAPI, 22 deg/s<br/>Reset automático en PLAY/STOP)"]
        AG["Action Graph (/World/ActionGraph)<br/>ROS2PublishJointState<br/>ROS2PublishOdometry<br/>ROS2SubscribeJointState (Gripper)<br/>Compare < 0.005 -> Surface Gripper"]
        UR3["Gemelo Digital<br/>/World/ur3 + Robotiq Hand-E<br/>(6 Revolute + Slider_1/2)"]
        EXT --> UR3
        AG --> UR3
        UR3 --> AG
    end

    JC -- "/joint_command<br/>(JointState, rad)" --> EXT
    RP -- "/gripper_joint_states<br/>(JointState, m)" --> AG
    AG -- "/joint_states<br/>(8 DOFs: 6 brazo + 2 sliders)" --> IK
    AG -- "/joint_states<br/>(Retroalimentación lazo cerrado)" --> RP
    AG -- "/ur3/isaac_pose<br/>(Odometry)" --> ROS2
```

### 3.1 Gemelo Digital UR3 + Robotiq Hand-E
* **Jerarquía USD:** El robot se instancia en `/World/ur3` con las 6 articulaciones revolutas estándar del UR3 (`shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint`) y el efector final Robotiq Hand-E acoplado rígidamente mediante `FixedJoint` a `wrist_3_link`.
* **Control de dedos y sujeción (*Surface Gripper*):** Los dos dedos prismáticos del Hand-E (`Slider_1`, `Slider_2`) responden al tópico `/gripper_joint_states` (en metros):
  * `GRIPPER_OPEN = 0.025 m`: dedos abiertos; el nodo `Compare (< 0.005)` en el Action Graph evalúa en `False` y mantiene el *Surface Gripper* liberado.
  * `GRIPPER_CLOSE = 0.004 m`: cierre calibrado con holgura suave (8 mm adicionales respecto a `0.000 m`) que cruza el umbral `< 0.005 m` activando el *Surface Gripper* sin aplastar ni expulsar el cubo en PhysX.
  * Tanto el cierre como la apertura se interpolan linealmente a 20 Hz durante `1.8 s` para evitar impactos bruscos en la simulación física.

### 3.2 Extensión Puente en Isaac Sim (`ur3.ros2.bridge_compat`)
Ubicada en `isaac_exts/ur3.ros2.bridge_compat/ur3/ros2/bridge_compat/extension.py`:
* **Suscripción:** Escucha `/joint_command` (`sensor_msgs/msg/JointState`) dentro del ciclo de física (`subscribe_physics_step_events`).
* **Actuación segura en Isaac Sim 6.2:** Localiza las 6 articulaciones `UsdPhysics.RevoluteJoint` bajo `/World/ur3` y actualiza sus atributos `UsdPhysics.DriveAPI("angular").GetTargetPositionAttr()` en grados.
* **Control de velocidad suave:** Aplica una rampa por paso de física limitada a `MAX_JOINT_SPEED_DEG_S = 22.0 deg/s` (configurable mediante la variable de entorno `UR3_MAX_DEG_PER_SEC`), eliminando sacudidas bruscas durante el traslado del cubo.
* **Reinicio determinista en Timeline:** Suscrita a `omni.timeline.TimelineEventType.STOP` y `PLAY`; al presionar **Stop** o **Play**, reinicia inmediatamente los 6 drives a `0.0°` y vacía cualquier mensaje previo en cola, asegurando que el robot permanezca en posición `HOME` hasta recibir comandos nuevos de ROS 2.

---

## 4. Arquitectura de Software en ROS 2 (`ur3_control_system`)

### 4.1 Módulos y nodos ejecutables
El paquete `ur3_control_system` (`ros2_ws/src/ur3_control_system`) expone los siguientes nodos principales:

| Ejecutable | Archivo fuente | Función principal |
| :--- | :--- | :--- |
| `joint_controller` | `ur3_joint_controller.py` | Escucha `/ur3/target_angles_deg` (6 ángulos en grados) y consola interactiva; convierte a radianes y publica `sensor_msgs/JointState` en `/joint_command`. |
| `ik_node` | `ur3_ik_node.py` | Solver analítico de cinemática inversa (IK) del UR3 con parámetros D-H (`d1=0.1519`, `a2=-0.24365`, `a3=-0.21325`, `d4=0.11235`, `d5=0.08535`, `d6=0.0819+0.0831=0.1650 m`), corrección de 180° en base y selección de la solución articular más cercana al estado actual de `/joint_states`. |
| `routine_pick` | `ur3_routine_pick.py` | Orquestador maestro de Pick & Place en **lazo cerrado**: espera a que las 6 articulaciones en `/joint_states` alcancen cada meta dentro de la tolerancia angular antes de accionar el gripper o pasar al siguiente waypoint; ejecuta interpolación suave del gripper y retorno a `HOME`. |
| `ur3_trajectory_planner` | `ur3_trajectory_planner.py` | Planeador cartesiano `MoveL` en línea recta con perfil polinomial quíntico suave $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ a 50 Hz. |
| `telemetry_streamer` / `telemetry_streamer_isaac` | `ur3_telemetry_streamer.py` / `ur3_telemetry_streamer_isaac.py` | Monitoreo de cinemática directa (D-H a brida `wrist_3_link`) y pose de Isaac Sim a 50 Hz. |
| `orchestrator` / `orchestrator_ik` / `orchestrator_isaac` | `ur3_orchestrator*.py` | Orquestadores auxiliares para pruebas de telemetría y envío de metas cartesianas/articulares. |

### 4.2 Archivos `launch` disponibles
* `ur3_routine_pick.launch.py` *(Demostración maestra)*: Lanza simultáneamente `joint_controller`, `ik_node` y `routine_pick` con `output='screen'` y `emulate_tty=True`.
* `ur3_ik.launch.py`: Lanza `joint_controller`, `ik_node` y `orchestrator_ik` para pruebas de IK cartesiana.
* `ur3_trajectory.launch.py`: Lanza `joint_controller`, `ik_node` y `trajectory_planner` para pruebas `MoveL`.
* `ur3_system.launch.py`: Lanza telemetría y control articular en modo `dh` o `isaac`.

### 4.3 Tabla completa de tópicos ROS 2 activos

| Tópico | Tipo de Mensaje | Publicador | Suscriptor(es) | Descripción |
| :--- | :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Isaac Sim (`ROS2PublishJointState`) | `ik_node`, `routine_pick`, `telemetry_streamer`, `trajectory_planner` | Posición, velocidad y esfuerzo real de los 8 DOFs (6 del UR3 + `Slider_1`, `Slider_2`). |
| `/joint_command` | `sensor_msgs/msg/JointState` | `joint_controller` | Isaac Sim (`ur3.ros2.bridge_compat`) | Consignas de posición articular en radianes para las 6 articulaciones del UR3. |
| `/gripper_joint_states` | `sensor_msgs/msg/JointState` | `routine_pick` | Isaac Sim (`ROS2SubscribeJointState`) | Posición objetivo en metros para `Slider_1` y `Slider_2` (`0.025 m` abierto / `0.004 m` cerrado). |
| `/ur3/target_pose` | `geometry_msgs/msg/PoseStamped` | `routine_pick` / `trajectory_planner` | `ik_node` | Pose cartesiana objetivo `[x, y, z]` y orientación Euler `[rx, ry, rz]`. |
| `/ur3/target_angles_deg` | `std_msgs/msg/Float64MultiArray` | `ik_node` / `routine_pick` (Home) | `joint_controller`, `routine_pick` | 6 ángulos articulares objetivo en grados. |
| `/ur3/isaac_pose` | `nav_msgs/msg/Odometry` | Isaac Sim (`ROS2PublishOdometry`) | `trajectory_planner`, `telemetry_streamer_isaac` | Pose de referencia del efector final reportada por Isaac Sim. |

---

## 5. Prueba Maestra de Validación: Rutina Pick & Place (`ur3_routine_pick.launch.py`)

### 5.1 Secuencia validada de 9 fases
El escenario posiciona el cubo objetivo en `[-0.30, 0.35]` m y la zona destino a 180° en `[0.30, -0.35]` m, con orientación de muñeca hacia abajo (`rx=3.140 rad, ry=0.0, rz=0.0`):

| Fase | Acción | Coordenadas / Consigna | Criterio de sincronización |
| :---: | :--- | :--- | :--- |
| **1** | Apertura inicial del gripper | `Slider_1/2 -> 0.025 m` | Interpolación `0.5 s` + espera `0.5 s` |
| **2** | Aproximación superior al cubo | `[-0.30, 0.35, 0.150] m` | Lazo cerrado: `error <= 2.5°` durante `0.35 s` |
| **3** | Descenso a cota de sujeción | `[-0.30, 0.35, 0.100] m` | Lazo cerrado: `error <= 1.5°` durante `0.50 s` |
| **4** | Cierre suave y enganche | `0.025 -> 0.004 m` (`< 0.005` activa Surface Gripper) | Interpolación `1.8 s` (20 Hz) + asentamiento `1.0 s` |
| **5** | Elevación y tránsito en arco 180° | `[-0.30, 0.35, 0.250]` → `[0.00, 0.42, 0.250]` → `[0.40, 0.00, 0.250]` → `[0.30, -0.35, 0.250] m` | Lazo cerrado en cada waypoint (`error <= 2.5°`) |
| **6** | Descenso a cota de liberación | `[0.30, -0.35, 0.130] m` (`+3 cm` sobre `Z_GRASP` para evitar colisión con piso) | Lazo cerrado: `error <= 1.5°` durante `0.50 s` |
| **7** | Apertura suave y liberación | `0.004 -> 0.025 m` (desactiva Surface Gripper) | Interpolación `1.8 s` (20 Hz) + asentamiento `1.0 s` |
| **8** | Retiro vertical seguro | `[0.30, -0.35, 0.250] m` | Lazo cerrado: `error <= 2.5°` durante `0.35 s` |
| **9** | Retorno a posición `HOME` | `[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]°` | Lazo cerrado: `error <= 2.5°` durante `0.35 s` |

### 5.2 Evidencias reales de ejecución recolectadas en la estación de trabajo

**1. Descubrimiento de tópicos activos (`ros2 topic list`) con Isaac Sim en Play:**
```text
/gripper_joint_states
/joint_command
/joint_states
/parameter_events
/rosout
/ur3/isaac_pose
```

**2. Lectura verificada de `/joint_states` (`ros2 topic echo /joint_states --once`):**
```yaml
name:
- shoulder_pan_joint
- shoulder_lift_joint
- elbow_joint
- wrist_1_joint
- wrist_2_joint
- wrist_3_joint
- Slider_1
- Slider_2
position: [0.0, 0.0012, 0.0005, 0.0, 0.0, 0.0, 0.025, 0.025]
```

**3. Nodos activos durante la prueba maestra (`ros2 node list`):**
```text
/ik_node
/joint_controller
/routine_pick
```

**4. Registro de ejecución completa (`ros2 launch ur3_control_system ur3_routine_pick.launch.py`, log `2026-12-02-13-37-18`):**
* Los 3 nodos iniciaron correctamente (`joint_controller.EXE`, `ik_node.EXE`, `routine_pick.EXE`).
* La extensión `ur3.ros2.bridge_compat` registró en el log de Isaac Sim:
  `Conectado vía USD DriveAPI (6 joints: ['elbow_joint', 'shoulder_lift_joint', 'shoulder_pan_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'], max_vel=22.0 deg/s)`.
* Duración total de la rutina completa de 9 fases (recoger cubo, trasladar 180°, soltar sin rebote y regresar a `HOME`): **~82.8 s** (ejecución fluida sin deslizamiento ni expulsión del cubo).

---

## 6. Guía Paso a Paso para Probar y Ejecutar la Simulación desde Cero

Esta guía permite a cualquier usuario nuevo levantar el sistema completo y ejecutar la prueba maestra de Pick & Place:

### 6.1 Requisitos previos
1. **NVIDIA Isaac Sim 6.2** instalado en `E:\isaacsim`.
2. **Pixi** instalado en Windows (`%USERPROFILE%\.pixi\bin`). Si es la primera vez en el equipo, instalar con:
   ```powershell
   iwr -useb https://pixi.sh/install.ps1 | iex
   Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned
   ```
3. **Repositorio clonado** y entorno ROS 2 Humble instalado + compilado (solo la primera vez):
   ```powershell
   git clone https://github.com/SebasEng/investigacion_NVIDIA_UR3.git
   cd investigacion_NVIDIA_UR3
   pixi install
   pixi run build-ws
   ```

### 6.2 Ejecución paso a paso
1. **Abrir NVIDIA Isaac Sim con ROS 2 Bridge y la extensión del UR3:**
   * Dar doble clic en `abrir_isaac_ros2.bat` (en la raíz del repositorio).
   * Este lanzador configura automáticamente `ROS_DISTRO=humble`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, agrega `E:\isaacsim\exts\isaacsim.ros2.core\humble\lib` al `PATH` y habilita `isaacsim.ros2.bridge` junto con `ur3.ros2.bridge_compat`.
2. **Cargar la escena validada en Isaac Sim:**
   * En Isaac Sim, ir a **File → Open** y seleccionar `Desktop\Collected_UR3_GRIPPER_V13\UR3_GRIPPER_V13.usd` (o la copia en `escenas_usd\UR3_GRIPPER_V13.usd`).
   * Presionar **Play (▶)**. El robot permanecerá en posición `HOME` (`0°`) esperando comandos.
3. **Abrir la terminal de ROS 2 Humble:**
   * Dar doble clic en `abrir_ros2.bat` *(o en PowerShell: `cd investigacion_NVIDIA_UR3` y `pixi shell`)*.
4. **Verificar comunicación con Isaac Sim:**
   ```powershell
   ros2 topic list
   ros2 topic echo /joint_states --once
   ```
   Confirmar que aparecen `/joint_states`, `/joint_command`, `/gripper_joint_states` y `/ur3/isaac_pose`.
5. **Ejecutar la prueba maestra de Pick & Place:**
   ```powershell
   ros2 launch ur3_control_system ur3_routine_pick.launch.py
   ```
   Al finalizar la rutina (cuando el robot regrese a `HOME`), presionar **`Ctrl+C`** en la terminal de ROS 2 y **Stop (■)** en Isaac Sim. Para repetir la prueba, basta con dar **Play (▶)** nuevamente y volver a lanzar `ros2 launch`.

### 6.3 Solución rápida de problemas comunes
* **PowerShell bloquea `pixi shell` (`ExecutionPolicy`):** ejecutar una sola vez `Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned` o usar `abrir_ros2.bat`.
* **No aparecen tópicos en `ros2 topic list`:** verificar que Isaac Sim se haya abierto con `abrir_isaac_ros2.bat` (no con `isaac-sim.bat` directo) y que la simulación esté en **Play (▶)**.
* **`pixi run build-ws` marca `Permission denied` en `.exe`:** cerrar cualquier `ros2 launch` activo con `Ctrl+C` antes de recompilar.
* **Ajustar velocidad del brazo o altura de liberación:** editar `MAX_JOINT_SPEED_DEG_S` en `isaac_exts/ur3.ros2.bridge_compat/ur3/ros2/bridge_compat/extension.py` o `Z_PLACE` / `GRIPPER_CLOSE` en `ros2_ws/src/ur3_control_system/ur3_control_system/ur3_routine_pick.py` (y recompilar con `pixi run build-ws`).

---

## 7. Estado frente al Protocolo y Preparación para Aprendizaje por Refuerzo (RL)

* **Etapas I, II y III (Completadas y validadas en Otoño 2026):** Infraestructura de simulación en NVIDIA Isaac Sim 6.2, gemelo digital UR3 + Robotiq Hand-E físicamente estable, comunicación bidireccional ROS 2 Humble, solver de cinemática inversa analítica, telemetría en tiempo real y prueba maestra de Pick & Place en lazo cerrado.
* **Etapas IV y V — Entrenamiento de Aprendizaje por Refuerzo (Pendientes para el siguiente periodo):** Se declara explícitamente que **el entrenamiento de agentes de Aprendizaje por Refuerzo aún no ha iniciado**. Sin embargo, todos los activos validados en este periodo —el gemelo digital UR3 + Hand-E, la calibración física de sujeción sin deslizamiento, el espacio de trabajo verificado, la telemetría de estados articulares y la rutina cinemática maestra de Pick & Place como *baseline* de referencia— conforman la plataforma lista para iniciar el entrenamiento paralelo en **NVIDIA Isaac Lab** en el siguiente semestre.
