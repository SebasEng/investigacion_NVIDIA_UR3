# Reporte de Resultados — Semestre Otoño 2026
## Gemelo Digital y Plataforma de Control en ROS 2 para el Manipulador Colaborativo UR3 con Gripper Robotiq Hand-E en NVIDIA Isaac Sim

**Institución:** Universidad Iberoamericana Ciudad de México (IBERO) — Departamento de Estudios en Ingeniería para la Innovación (DEII) / IMSC  
**Convocatoria:** Convocatoria Extraordinaria de Proyectos de Investigación en Inteligencia Artificial (DINVP)  
**Proyecto de Investigación:** *Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac*  
**Investigador Responsable:** Mtro. Julio Antonio Caballero Mora (Académico TC — DEII / IMSC)  
**Periodo Reportado:** Semestre Otoño 2026 (agosto – diciembre 2026)  
**Repositorio:** <https://github.com/SebasEng/investigacion_NVIDIA_UR3>  
**Versión LaTeX (Overleaf):** [`docs/Reporte_Resultados_Otono_2026.tex`](Reporte_Resultados_Otono_2026.tex)

---

## 1. Resumen Ejecutivo y Estado frente al Protocolo de Investigación

El presente documento reporta los resultados técnicos y avances consolidados durante el semestre **Otoño 2026** dentro del proyecto de investigación *"Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac"*.

El objetivo global de la investigación consiste en construir un gemelo digital físicamente preciso del robot colaborativo **Universal Robots UR3 CB-Series** equipado con el efector final **Robotiq Hand-E** dentro del ecosistema **NVIDIA Isaac**, con el fin de habilitar posteriormente el entrenamiento seguro y paralelizado de políticas de Aprendizaje por Refuerzo Profundo (*Deep Reinforcement Learning*, DRL) para tareas de manipulación (*pick and place*) y transferencia futura al hardware físico (*Sim2Real*).

Durante el periodo reportado se completaron y validaron satisfactoriamente las **Etapas I, II y III** del cronograma original del protocolo:

* **Infraestructura operativa de alto rendimiento:** Despliegue y puesta en marcha de **NVIDIA Isaac Sim 6.2** acelerado por GPU (**NVIDIA RTX Pro 6000 Blackwell**, 49 GB VRAM) integrado en comunicación bidireccional de baja latencia con **ROS 2 Humble** mediante protocolo FastDDS sobre UDPv4.
* **Gemelo Digital UR3 + Robotiq Hand-E físicamente validado:** Ensamble modular en formato USD con acoplamiento cinemático rígido (`FixedJoint`), dedos prismáticos actuados (`Slider_1`, `Slider_2`) y mecanismo de sujeción controlada (*Surface Gripper*) libre de colisiones espurias o inestabilidades del motor físico PhysX.
* **Arquitectura de control y cinemática inversa en ROS 2:** Desarrollo completo del paquete `ur3_control_system` (controlador articular, solver analítico de cinemática inversa con parámetros Denavit-Hartenberg extendidos al TCP del gripper, planeador cartesiano `MoveL`, telemetría a 50 Hz y orquestador sincronizado en lazo cerrado), junto con una extensión dedicada en Isaac Sim (`ur3.ros2.bridge_compat`).
* **Prueba maestra de validación (*Pick & Place*):** Ejecución integral, reproducible y exitosa de una rutina autónoma de sujeción de un cubo con fuerza controlada, elevación vertical, traslado aéreo en arco de 180°, liberación suave en zona destino y retorno a posición `HOME` en un tiempo aproximado de **82.8 s**.

> **Estado transparente frente al Aprendizaje por Refuerzo (RL):**  
> A la fecha de cierre de este informe, **las Etapas IV y V correspondientes al entrenamiento de agentes mediante Aprendizaje por Refuerzo aún no han dado inicio**. No obstante, toda la plataforma experimental virtual, el modelo físico validado del UR3 + Robotiq Hand-E, la telemetría articular en tiempo real y la rutina maestra cinemática de *pick and place* quedan completamente operativos y documentados, conformando la base técnica indispensable para iniciar el entrenamiento paralelo en **NVIDIA Isaac Lab** en el siguiente periodo.

### Estado de avance respecto al cronograma del protocolo

| Etapa | Descripción (Protocolo) | Estado | Evidencia / Entregable consolidado |
| :---: | :--- | :---: | :--- |
| **I** | Familiarización con infraestructura GPU | **Completada** | Comprensión del ecosistema NVIDIA Omniverse, Isaac Sim y aprovechamiento de aceleración GPU. |
| **II** | Configuración y puesta en marcha del entorno | **Completada** | Isaac Sim 6.2 + ROS 2 Humble (Pixi/RoboStack) + FastDDS UDPv4 + lanzadores automatizados (`.bat`). |
| **III** | Desarrollo y validación del Gemelo Digital UR3 | **Completada y Validada** | Escena `UR3_GRIPPER_V13.usd`, extensión `ur3.ros2.bridge_compat`, paquete `ur3_control_system` y prueba maestra *Pick & Place* con IK analítica. |
| **IV** | Diseño e implementación de entorno RL | **Pendiente (Base lista)** | Sin entrenamiento iniciado; gemelo digital, contacto del cubo y *baseline* cinemático listos para Isaac Lab. |
| **V** | Escalamiento en GPUs y convergencia RL | **Pendiente** | Programado para el siguiente ciclo de investigación una vez definidas las funciones de recompensa. |
| **VI** | Cierre parcial y generación de entregables | **En curso** | Manual de integración (`Manual.tex`), guía de reproducibilidad y presente Reporte de Resultados Otoño 2026. |

---

## 2. Arquitectura Operativa Actual del Sistema

El sistema opera de manera integrada en una estación de trabajo de alto rendimiento con **Windows 11**, ejecutando de forma nativa tanto **NVIDIA Isaac Sim 6.2** como **ROS 2 Humble Desktop** (gestionado mediante un entorno reproducible **Pixi / RoboStack** definido en `pixi.toml` y `pixi.lock`). Esta configuración elimina capas intermedias de virtualización de red y permite la comunicación directa entre el motor de simulación física PhysX y los nodos de control robótico.

### 2.1 Especificaciones del Entorno de Cómputo y Software

| Componente | Especificación Verificada |
| :--- | :--- |
| **Sistema Operativo** | Windows 11 Education (Versión 25H2, Build 26200) |
| **Procesador (CPU)** | Intel(R) Xeon(R) 6710E (24 núcleos / 24 hilos) |
| **Memoria RAM** | 128 GB (131,071 MB) |
| **GPU / Driver / CUDA** | NVIDIA RTX Pro 6000 Blackwell (49 GB VRAM) / Driver `596.86` / CUDA `13.2` |
| **Simulador** | NVIDIA Isaac Sim `6.2.0-rc.14` (`E:\isaacsim`) |
| **Middleware ROS 2** | ROS 2 `humble` Desktop (RoboStack vía Pixi, `pixi.toml`) |
| **RMW / Transporte DDS** | `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` |
| **Extensiones Isaac Sim** | `isaacsim.ros2.bridge-5.1.4`, `isaacsim.ros2.core-1.11.2`, `ur3.ros2.bridge_compat-1.0.0` |

> **Diseño de comunicación DDS determinista (`UDPv4`):**  
> Dado que NVIDIA Isaac Sim 6.2 utiliza sus bibliotecas internas de ROS 2 Humble (`isaacsim.ros2.core\humble\lib`) mientras que el workspace de control corre sobre el entorno ROS 2 Humble de Pixi/RoboStack en el mismo host, ambos procesos fijan explícitamente `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Esto evita conflictos de memoria compartida (SHM) entre distintas compilaciones de FastDDS y garantiza descubrimiento instantáneo y entrega determinista de tópicos por *loopback*.

### 2.2 Diagrama de Flujo de Datos e Interacción Isaac Sim ↔ ROS 2

```mermaid
flowchart LR
    subgraph ROS2["ROS 2 Humble (Pixi / RoboStack)"]
        RP["ur3_routine_pick<br/>(Orquestador Pick & Place<br/>Lazo cerrado)"]
        IK["ur3_ik_node<br/>(Solver IK Analítico D-H<br/>d6 = 0.1650 m)"]
        JC["ur3_joint_controller<br/>(Grados -> Radianes)"]
        RP -- "/ur3/target_pose<br/>(PoseStamped)" --> IK
        IK -- "/ur3/target_angles_deg<br/>(Float64MultiArray)" --> JC
        RP -- "/ur3/target_angles_deg<br/>(HOME 0°)" --> JC
    end

    subgraph ISAAC["NVIDIA Isaac Sim 6.2 (PhysX + USD)"]
        AG["Action Graph (/World/ActionGraph)<br/>ROS2PublishJointState / Odometry<br/>ROS2SubscribeJointState (Gripper)<br/>Compare < 0.005 -> Surface Gripper"]
        UR3["Gemelo Digital USD<br/>/World/ur3 + Robotiq Hand-E<br/>(6 Revolute + Slider_1/2 + Cubo)"]
        EXT["Extensión ur3.ros2.bridge_compat<br/>(UsdPhysics.DriveAPI, 22 deg/s<br/>Reset automático PLAY/STOP)"]
        EXT --> UR3
        AG --> UR3
        UR3 --> AG
    end

    JC -- "/joint_command<br/>(JointState, rad)" --> EXT
    RP -- "/gripper_joint_states<br/>(JointState, m)" --> AG
    AG -- "/joint_states<br/>(8 DOFs: 6 brazo + 2 sliders)" --> IK
    AG -- "/joint_states<br/>(Retroalimentación lazo cerrado)" --> RP
```

---

## 3. Desarrollo y Validación del Gemelo Digital (UR3 + Robotiq Hand-E)

La construcción del gemelo digital partió del procedimiento metodológico documentado en el *Manual de Integración* (`docs/Manual.tex`), basado en la técnica de reemparentamiento y acoplamiento cinemático en jerarquía USD pura (sin dependencias de ensambladores externos), y evolucionó hasta una escena física autocontenida (`Collected_UR3_GRIPPER_V13/UR3_GRIPPER_V13.usd`) lista para tareas de manipulación.

### 3.1 Integración Mecánica en USD y Acoplamiento Rígido (`FixedJoint`)

1. **Habilitación del puente ROS 2:** Activación y autocarga de la extensión `isaacsim.ros2.bridge` en el panel de extensiones de Isaac Sim.
2. **Instanciación de los assets oficiales:** Importación del brazo `Isaac/Robots/UniversalRobots/ur3/ur3.usd` y de la pinza paralela editable `Isaac/Robots/Robotiq/Hand-E/Robotiq_Hand_E_edit.usd` bajo la raíz `/World`.
3. **Alineación por reemparentamiento (*Reparenting*):** Configurando *Keep prim world transform when reparenting = Ask*, se trasladó el gripper hacia `/World/ur3/wrist_3_link/ft_frame` preservando su transformación local y se restauró bajo `/World` heredando la transformación de la brida, ajustando las rotaciones cartesianas en *Property → Transform*.
4. **Vinculación física independiente:** Se conservó intacta la cadena cinemática original del UR3 (`wrist_3_joint` uniendo `wrist_2_link` con `wrist_3_link`) y se creó una junta fija independiente (`FixedJoint`) vinculando **Body 0** = `/World/ur3/wrist_3_link` con **Body 1** = `/World/Robotiq_Hand_E_edit/base_link`. Al iniciar el solver PhysX, ambos cuerpos permanecen rígidamente acoplados sin oscilaciones ni desprendimientos.

![Extensión ros2.bridge habilitada](figuras/ros2_bridge_extension.png)  
![UR3 instanciado en el visor de Isaac Sim](figuras/ur3_visor.png)  
![Jerarquía USD inicial bajo /World](figuras/imagen_1_jerarquia_stage.png)  
![Alineación de transformación del Hand-E](figuras/imagen_2_transformacion_gripper.png)  
![Configuración del FixedJoint independiente](figuras/4.png)

### 3.2 Actuación del Gripper y Sujeción Física Controlada (*Surface Gripper*)

Sobre la escena ensamblada (`UR3_GRIPPER_V13.usd`), se configuró el escenario de manipulación con plano de colisión (`GroundPlane`), cubo objetivo (`Cube`) y grupo de colisión del efector (`RobotGripperGroup`). Para lograr un agarre físicamente estable sin aplastamiento ni expulsión elástica del cubo en PhysX, se integró una lógica híbrida en `/World/ActionGraph`:

* Los dedos prismáticos `Slider_1` y `Slider_2` reciben su apertura en metros a través del tópico `/gripper_joint_states`.
* **Estado abierto (`GRIPPER_OPEN = 0.025 m`):** El comparador `Compare (< 0.005)` del *Action Graph* evalúa en `False`, manteniendo desactivado el *Surface Gripper*.
* **Estado cerrado con fuerza controlada (`GRIPPER_CLOSE = 0.004 m`):** Al interpolarse suavemente el cierre desde `0.025 m` hasta `0.004 m` en `1.8 s` a 20 Hz, los dedos abrazan el cubo con una holgura calibrada que evita sobrecompresión y cruzan el umbral `< 0.005 m`, activando el *Surface Gripper* para sostener la pieza con firmeza durante todo el traslado aéreo.

---

## 4. Software de Control en ROS 2 (`ur3_control_system`) y Puente con Isaac Sim

### 4.1 Extensión Puente en Isaac Sim (`ur3.ros2.bridge_compat`)

Desarrollada en `isaac_exts/ur3.ros2.bridge_compat/ur3/ros2/bridge_compat/extension.py`, se carga automáticamente al iniciar Isaac Sim 6.2:
* **Integración con el ciclo de física:** Se suscribe a `/joint_command` (`sensor_msgs/msg/JointState`) dentro de `omni.physx.subscribe_physics_step_events`.
* **Actuación directa por `UsdPhysics.DriveAPI`:** Localiza las 6 juntas revolutas (`shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint`) bajo `/World/ur3` y escribe sus metas angulares en grados.
* **Limitador de velocidad angular:** Aplica una rampa suave limitada a $v_{\max} = 22.0^\circ/\text{s}$ (configurable vía `UR3_MAX_DEG_PER_SEC`), eliminando aceleraciones bruscas.
* **Reinicio determinista en *Timeline*:** Ante eventos `STOP` o `PLAY`, reinicia los 6 drives a `0.0°` y purga mensajes residuales en cola, asegurando inicio limpio en `HOME`.

### 4.2 Módulos y Nodos del Paquete ROS 2 `ur3_control_system`

| Ejecutable | Archivo fuente | Función técnica |
| :--- | :--- | :--- |
| `joint_controller` | `ur3_joint_controller.py` | Se suscribe a `/ur3/target_angles_deg` (6 ángulos en grados) y consola interactiva; convierte a radianes y publica `JointState` en `/joint_command`. |
| `ik_node` | `ur3_ik_node.py` | Solver analítico de cinemática inversa (IK) del UR3 con parámetros D-H extendidos ($d_6 = 0.1650\,$m), compensación de 180° en base y selección de la rama óptima de mínima distancia articular respecto a `/joint_states`. |
| `routine_pick` | `ur3_routine_pick.py` | Orquestador maestro de *Pick & Place* en **lazo cerrado**: valida llegada articular por retroalimentación de `/joint_states` antes de cada transición, controla suavemente el gripper y retorna a `HOME`. |
| `ur3_trajectory_planner` | `ur3_trajectory_planner.py` | Planeador cartesiano `MoveL` en línea recta a 50 Hz con perfil polinomial quíntico suave $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$. |
| `telemetry_streamer` | `ur3_telemetry_streamer.py` | Cálculo de cinemática directa D-H y despliegue tabular en tiempo real a 50 Hz. |
| `telemetry_streamer_isaac` | `ur3_telemetry_streamer_isaac.py` | Monitoreo en tiempo real de la pose reportada directamente por Isaac Sim en `/ur3/isaac_pose`. |

### 4.3 Formulación Matemática de la Cinemática Inversa (`ur3_ik_node`)

El nodo `ik_node` resuelve analíticamente las hasta 8 ramas cinemáticas del UR3 empleando los parámetros Denavit-Hartenberg en metros:

$$d_1 = 0.1519, \quad a_2 = -0.24365, \quad a_3 = -0.21325, \quad d_4 = 0.11235, \quad d_5 = 0.08535$$

incorporando la extensión geométrica del efector final Robotiq Hand-E:

$$d_6 = d_{6,\text{UR3}} + \Delta_{\text{Hand-E}} = 0.0819 + 0.0831 = 0.1650\;\text{m}$$

Aplicando la compensación de rotación de 180° alrededor del eje $Z$ de la base ($x_{\text{ur}} = -x$, $y_{\text{ur}} = -y$, $z_{\text{ur}} = z$, $\mathbf{R}_{\text{ur}} = \mathbf{R}_z(\pi)\mathbf{R}$), el solver selecciona automáticamente entre todas las ramas válidas $\mathbf{q}^{(k)} \in \mathbb{R}^6$ la solución más cercana al estado actual $\mathbf{q}_{\text{actual}}$ leído de `/joint_states`:

$$\mathbf{q}^* = \arg\min_{k} \sum_{i=1}^{6} \left[\operatorname{atan2}\!\left(\sin(q_i^{(k)} - q_{i,\text{actual}}),\,\cos(q_i^{(k)} - q_{i,\text{actual}})\right)\right]^2$$

### 4.4 Mapa Completo de Tópicos ROS 2 y Archivos `launch`

El archivo `launch/ur3_routine_pick.launch.py` levanta en un solo comando `joint_controller`, `ik_node` y `routine_pick` (complementado por `ur3_ik.launch.py`, `ur3_trajectory.launch.py` y `ur3_system.launch.py`).

| Tópico | Tipo de mensaje | Publicador | Suscriptor(es) y propósito |
| :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/JointState` | Isaac Sim (`ActionGraph`) | `ik_node`, `routine_pick`, `telemetry_streamer`: estado real de los 8 DOFs (6 brazo + 2 sliders). |
| `/joint_command` | `sensor_msgs/JointState` | `joint_controller` | Isaac Sim (`ur3.ros2.bridge_compat`): consignas articulares en radianes para el UR3. |
| `/gripper_joint_states` | `sensor_msgs/JointState` | `routine_pick` | Isaac Sim (`ActionGraph`): apertura/cierre en metros para `Slider_1` y `Slider_2`. |
| `/ur3/target_pose` | `geometry_msgs/PoseStamped` | `routine_pick` / `planner` | `ik_node`: pose cartesiana objetivo $[x, y, z]$ y orientación $[r_x, r_y, r_z]$. |
| `/ur3/target_angles_deg` | `std_msgs/Float64MultiArray` | `ik_node` / `routine_pick` | `joint_controller`, `routine_pick`: 6 ángulos objetivo en grados. |
| `/ur3/isaac_pose` | `nav_msgs/Odometry` | Isaac Sim (`ActionGraph`) | `trajectory_planner`, `telemetry_streamer_isaac`: pose en mundo del efector. |

---

## 5. Prueba Maestra de Validación: Rutina *Pick & Place* con Cinemática Inversa

### 5.1 Secuencia Sincronizada de 9 Fases

El cubo objetivo se ubica en `[-0.30, 0.35] m` y la zona destino a 180° en `[0.30, -0.35] m`, manteniendo la muñeca hacia abajo (`rx=3.140 rad, ry=0.0, rz=0.0`):

| Fase | Acción | Consigna / Coordenadas | Criterio de sincronización |
| :---: | :--- | :--- | :--- |
| **1** | Apertura inicial | `Slider_1/2 -> 0.025 m` | Interpolación `0.5 s` + espera `0.5 s` |
| **2** | Aproximación superior | `[-0.30, 0.35, 0.150] m` | Error máx. ≤ 2.5° por `0.35 s` |
| **3** | Descenso al cubo | `[-0.30, 0.35, 0.100] m` | Error máx. ≤ 1.5° por `0.50 s` |
| **4** | Cierre suave / agarre | `0.025 -> 0.004 m` (`< 0.005`) | Interpolación `1.8 s` (20 Hz) + `1.0 s` |
| **5** | Elevación y arco 180° | `[-0.30, 0.35, 0.250]` → `[0.00, 0.42, 0.250]` → `[0.40, 0.00, 0.250]` → `[0.30, -0.35, 0.250] m` | Lazo cerrado en cada waypoint (≤ 2.5°) |
| **6** | Descenso en destino | `[0.30, -0.35, 0.130] m` | Error máx. ≤ 1.5° por `0.50 s` |
| **7** | Apertura y liberación | `0.004 -> 0.025 m` | Interpolación `1.8 s` (20 Hz) + `1.0 s` |
| **8** | Retiro vertical seguro | `[0.30, -0.35, 0.250] m` | Error máx. ≤ 2.5° por `0.35 s` |
| **9** | Retorno a `HOME` | `[0, 0, 0, 0, 0, 0]°` | Error máx. ≤ 2.5° por `0.35 s` |

### 5.2 Resultados Cuantitativos y Verificación en Terminal

* **Tópicos verificados (`ros2 topic list`):** `/gripper_joint_states`, `/joint_command`, `/joint_states`, `/ur3/isaac_pose`.
* **Nodos activos (`ros2 node list`):** `/ik_node`, `/joint_controller`, `/routine_pick`.
* **Tiempo total de ciclo verificado (log `2026-12-02-13-37-18`):** **~82.8 s** para las 9 fases completas, sin deslizamiento ni expulsión del cubo y con aterrizaje limpio en destino.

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

### 5.3 Evidencia Visual Secuencial de la Ejecución

| Fase | Captura |
| :--- | :--- |
| **01. Estado inicial (`HOME`) y tópicos ROS 2** | ![Estado inicial](evidencias/figuras/01_estado_inicial_home_y_topicos_ros2.png) |
| **02. Lanzamiento de nodos y aproximación por IK sobre el cubo** | ![Aproximación al cubo](evidencias/figuras/02_aproximacion_y_descenso_al_cubo.png) |
| **03. Cierre suave del Hand-E y elevación vertical del cubo** | ![Agarre y elevación](evidencias/figuras/03_agarre_y_elevacion_del_cubo.png) |
| **04. Tránsito aéreo por el primer waypoint del arco** | ![Tránsito arco 1](evidencias/figuras/04_transito_aereo_arco_1.png) |
| **05. Rotación de 180° por el segundo waypoint aéreo** | ![Tránsito arco 2](evidencias/figuras/05_transito_aereo_arco_2.png) |
| **06. Descenso vertical en zona de colocación** | ![Descenso destino](evidencias/figuras/06_descenso_en_zona_destino.png) |
| **07. Apertura del gripper, liberación del cubo y retiro** | ![Liberación y retiro](evidencias/figuras/07_liberacion_del_cubo_y_retiro.png) |
| **08. Retorno a `HOME` con el cubo depositado en destino** | ![Retorno a HOME](evidencias/figuras/08_retorno_home_rutina_completada.png) |

---

## 6. Guía de Reproducibilidad para un Usuario Nuevo

### 6.1 Requisitos Previos e Instalación Inicial (Única Vez)
1. **NVIDIA Isaac Sim 6.2** instalado en `E:\isaacsim` y GPU NVIDIA compatible.
2. Instalar **Pixi** en PowerShell:
   ```powershell
   iwr -useb https://pixi.sh/install.ps1 | iex
   Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned
   ```
3. Clonar el repositorio, instalar ROS 2 Humble y compilar el workspace:
   ```powershell
   git clone https://github.com/SebasEng/investigacion_NVIDIA_UR3.git
   cd investigacion_NVIDIA_UR3
   pixi install
   pixi run build-ws
   ```

### 6.2 Ejecución Paso a Paso de la Simulación
1. **Iniciar NVIDIA Isaac Sim:** Dar doble clic en `abrir_isaac_ros2.bat` (configura `ROS_DISTRO=humble`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` y habilita `isaacsim.ros2.bridge` + `ur3.ros2.bridge_compat`).
2. **Abrir escena e iniciar física:** En Isaac Sim ir a **File → Open**, cargar `Collected_UR3_GRIPPER_V13\UR3_GRIPPER_V13.usd` (o `escenas_usd\UR3_GRIPPER_V13.usd`) y presionar **Play (▶)**.
3. **Abrir consola ROS 2 Humble:** Dar doble clic en `abrir_ros2.bat` (o ejecutar `pixi shell` dentro del repositorio).
4. **Verificar conectividad DDS:**
   ```powershell
   ros2 topic list
   ros2 topic echo /joint_states --once
   ```
5. **Ejecutar la prueba maestra *Pick & Place*:**
   ```powershell
   ros2 launch ur3_control_system ur3_routine_pick.launch.py
   ```
   Al finalizar en `HOME`, presionar `Ctrl+C` en la terminal y **Stop (■)** en Isaac Sim.

### 6.3 Solución Rápida de Problemas Comunes
* **Bloqueo de PowerShell (`ExecutionPolicy`):** ejecutar una sola vez `Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned`.
* **Ausencia de tópicos en `ros2 topic list`:** verificar que Isaac Sim fue abierto con `abrir_isaac_ros2.bat` y que la simulación esté en **Play (▶)**.
* **`Permission denied` al recompilar con `pixi run build-ws`:** detener previamente cualquier `ros2 launch` activo con `Ctrl+C`.

---

## 7. Preparación para Aprendizaje por Refuerzo (RL) y Hoja de Ruta

Se declara con total claridad que **las etapas de Aprendizaje por Refuerzo Profundo (Etapas IV y V del protocolo) todavía no han comenzado**. No obstante, los avances validados en Otoño 2026 resuelven los requisitos técnicos críticos previos al entrenamiento de IA incorporada:

1. **Gemelo digital físicamente estable:** `UR3_GRIPPER_V13.usd` valida la dinámica rígida del UR3 + Robotiq Hand-E sin desprendimientos en PhysX.
2. **Modelo de contacto y sujeción validado:** La interacción entre dedos, cubo y *Surface Gripper* provee un criterio claro y estable de agarre exitoso.
3. **Referencia cinemática (*Baseline*):** La rutina maestra de *Pick & Place* por IK proporciona referencia cuantitativa de espacio de trabajo, cotas seguras y tiempo de ciclo para diseñar funciones de recompensa y comparar políticas neuronales.
4. **Infraestructura GPU lista para paralelización:** Los 49 GB de VRAM de la GPU NVIDIA RTX Pro 6000 Blackwell permiten escalar a cientos/miles de entornos paralelos en **NVIDIA Isaac Lab**.

**Próximos pasos (siguiente semestre):**
* Migrar el gemelo digital UR3 + Hand-E y la tarea de manipulación a **NVIDIA Isaac Lab**.
* Diseñar funciones de recompensa para *pick and place* con geometrías/posiciones variables y optimización de posturas articulares seguras.
* Entrenar políticas de RL en paralelo (p. ej., PPO), analizar convergencia/hiperparámetros y evaluar transferencia *Sim2Real*.

---

## 8. Conclusiones

Durante el semestre Otoño 2026 se consolidó la plataforma integral de simulación y control del proyecto *Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac*. La integración nativa de **NVIDIA Isaac Sim 6.2** y **ROS 2 Humble**, junto con la extensión `ur3.ros2.bridge_compat` y el paquete `ur3_control_system`, permitió validar en lazo cerrado una rutina completa de *pick and place* con cinemática inversa analítica y agarre controlado del Robotiq Hand-E. Con las Etapas I, II y III concluidas y documentadas para cualquier usuario nuevo, el proyecto queda completamente listo para iniciar el entrenamiento de agentes de Aprendizaje por Refuerzo en NVIDIA Isaac Lab.

---

## 9. Referencias Bibliográficas

1. A. Wolniakowski, J. J. Quintana, M. Diaz, K. Miatliuk, y M. A. Ferrer, *"Towards human-like kinematics in industrial robotic arms: A case study on a UR3 robot,"* Proceedings - International Carnahan Conference on Security Technology (ICCST), 2021, doi: `10.1109/ICCST49569.2021.9717393`.
2. L. Brunke et al., *"Safe Learning in Robotics: From Learning-Based Control to Safe Reinforcement Learning,"* Annual Review of Control, Robotics, and Autonomous Systems, vol. 5, pp. 411–444, 2022, doi: `10.1146/annurev-control-042920-020211`.
3. O. Kroemer, S. Niekum, y G. Konidaris, *"A Review of Robot Learning for Manipulation: Challenges, Representations, and Algorithms,"* Journal of Machine Learning Research, vol. 22, pp. 1–82, 2021.
4. X. Zhang, G. Li, S. Shokouhi, y M. W. L. Thein, *"Modern Control Meets Machine Learning: A Review and Taxonomy of Synergistic Approaches for Robotics Applications,"* Actuators, vol. 15, no. 5, p. 235, 2026, doi: `10.3390/ACT15050235`.
5. G. Dulac-Arnold et al., *"Challenges of real-world reinforcement learning: definitions, benchmarks and analysis,"* Machine Learning, vol. 110, no. 9, pp. 2419–2468, 2021, doi: `10.1007/S10994-021-05961-4`.
6. J. Ibarz, J. Tan, C. Finn, M. Kalakrishnan, P. Pastor, y S. Levine, *"How to train your robot with deep reinforcement learning: lessons we have learned,"* International Journal of Robotics Research, vol. 40, no. 4–5, pp. 698–721, 2021, doi: `10.1177/0278364920987859`.
7. Q. Miao, Y. Lv, M. Huang, X. Wang, y F. Y. Wang, *"Parallel Learning: Overview and Perspective for Computational Learning Across Syn2Real and Sim2Real,"* IEEE/CAA Journal of Automatica Sinica, vol. 10, no. 3, pp. 603–631, 2023, doi: `10.1109/JAS.2023.123375`.
8. X. Hu, S. Li, T. Huang, B. Tang, R. Huai, y L. Chen, *"How Simulation Helps Autonomous Driving: A Survey of Sim2real, Digital Twins, and Parallel Intelligence,"* IEEE Transactions on Intelligent Vehicles, vol. 9, no. 1, pp. 593–612, 2024, doi: `10.1109/TIV.2023.3312777`.
