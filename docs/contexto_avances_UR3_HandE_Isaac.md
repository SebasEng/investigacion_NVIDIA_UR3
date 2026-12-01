# Contexto general y avances: gemelo digital UR3 + Robotiq Hand-E en Isaac Sim

**Proyecto:** Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac
**Investigador responsable:** Mtro. Julio Caballero
**Corte de este documento:** 5 de octubre de 2026
**Fase actual:** III (gemelo digital fiel al UR3 CB-Series), cerrando hacia IV (entorno de RL)

> Propósito: servir de base común de lo avanzado hasta hoy. Separa con claridad lo **verificado** (medido, leído en archivos reales o visto en capturas) de lo **pendiente o supuesto**. Nada aquí diseña funciones de recompensa ni lógica de RL.

---

## 1. Objetivo y criterio de éxito

- **Objetivo final del proyecto:** validar el gemelo digital contra la realidad física del UR3.
- **Objetivo de configuración actual:** que el UR3 + Hand-E en Isaac Sim se parezca a lo que ya existe en RoboDK, donde la brida de `wrist_3` y el gripper embonan de forma perfecta (montaje al ras, offset cero).
- **Definición de TCP acordada:** el punto medio entre las puntas de los dedos con el gripper **cerrado**.
- **Archivo de trabajo para pruebas de sistemas de referencia:** `HERNY.usd`. Cuando se replique correctamente, se porta a `ur3_gripper_nuevo.usd` (el que contiene el Action Graph).

## 2. Asignaciones acordadas con Julio

| # | Asignación | Estado |
|---|---|---|
| a | Cuadrar el sistema de referencia del gripper en Isaac para que sea equivalente al de RoboDK (opcional, pendiente de revisión) | En curso, ver secciones 5 y 6 |
| b | Controlar abrir/cerrar del gripper | Sin avance; no hay control por ROS |
| c | Definir la pose HOME para UR3 + gripper | Pendiente |
| d | Buscar un nodo ROS 2 de cinemática inversa del UR3 (el nodo de Christian Beltrán usa MoveIt) | Pendiente |

---

## 3. Infraestructura (según el manual de Julio, 8 sep 2026)

- **Isaac Sim 5.0** en Windows nativo (`C:\isaac-sim\isaac-sim.bat`), extensión `ros2.bridge` habilitada.
- **ROS 2 Humble** en WSL2, distro `ROS2-Jammy` (acceso con `wsl -d ROS2-Jammy`).
- **FastDDS entre Windows y WSL** mediante `netsh portproxy` en los puertos 7400, 7410 y 9387.
- Se verifica con la prueba del reloj (clock) antes de conectar el robot.
- Workspace ROS: `/home/investigacionnvidia/ros2_ws`, paquete `ur3_control_system`.

---

## 4. Trabajo de Sebas (lo que ya existía)

### 4.1 Paquete ROS 2 `ur3_control_system`

Es la capa de control y telemetría por ROS. Funciona en lazo abierto.

| Archivo | Qué hace |
|---|---|
| `ur3_joint_controller.py` | Nodo central. Se suscribe a `/ur3/target_angles_deg` (Float64MultiArray), convierte grados a radianes y publica un `JointState` en `/joint_command` con los nombres `shoulder_pan_joint` … `wrist_3_joint`. Incluye un hilo de entrada por consola. |
| `ur3_orchestrator.py` y `ur3_orchestrator_isaac.py` | Casi duplicados. Publican una secuencia de poses con `time.sleep(4.0)` entre cada una (lazo abierto, sin confirmar llegada). |
| `ur3_telemetry_streamer.py` | A 50 Hz, se suscribe a `/joint_states`, calcula cinemática directa con parámetros D-H hasta la brida de `wrist_3` e imprime X/Y/Z (mm), Rx/Ry/Rz y cuaternión. |
| `ur3_telemetry_streamer_isaac.py` | Misma tabla, pero tomando la pose desde `/ur3/isaac_pose` (Odometry). |
| `test_get_pose.py` / `test_get_pose_isaac.py` | Versiones de captura única. |
| `test_send_pose.py` | Publica 6 ángulos en `/joint_command` en 5 ráfagas a 20 ms. |
| `launch/ur3_system.launch.py` | Argumento `mode:=dh|isaac`. |
| `setup.py` | Registra `telemetry_streamer`, `orchestrator`, `telemetry_streamer_isaac`, `orchestrator_isaac`, `joint_controller`. Los `test_*` no están registrados. |

**Poses definidas por Sebas (grados):**

| Pose | Ángulos |
|---|---|
| HOME | `[0, -90, 0, -90, 0, 0]` |
| READY | `[0, -60, 90, -120, -90, 0]` |
| PICK_APPROACH | `[45, -45, 75, -120, -90, 45]` |
| PLACE_APPROACH | `[-45, -50, 80, -120, -90, -45]` |
| ZERO (solo versión D-H) | `[0, 0, 0, 0, 0, 0]` |

**Parámetros D-H del UR3 usados en su código** (a, alpha, d): (0, π/2, 0.1519), (−0.24365, 0, 0), (−0.21325, 0, 0), (0, π/2, 0.11235), (0, −π/2, 0.08535), (0, 0, 0.0819).

**Topics usados:** `/joint_states`, `/joint_command`, `/ur3/isaac_pose`, `/ur3/target_angles_deg`.

### 4.2 Escena en Isaac: `ur3_gripper_nuevo.usd`

Familia de archivos equivalentes: `ur3_gripper_nuevo - copia.usd`, `prueba.usd`, `modelo_ejemplo_bueno.usd` (este sin Action Graph ni GroundPlane). Los respaldos están en `respaldo/`.

- `/World/ur3`: payload `.../Isaac/5.0/Isaac/Robots/UniversalRobots/ur3/ur3.usd`.
- `/World/Robotiq_Hand_E_edit`: payload `.../Robotiq/Hand-E/Robotiq_Hand_E_edit.usd`, con `rotateZYX (180, 90, 180)`.
- **FixedJoint de Sebas** en `/World/Robotiq_Hand_E_edit/base_link/FixedJoint`:

| Campo | Valor |
|---|---|
| body0 | `/World/ur3/wrist_3_link` |
| body1 | `/World/Robotiq_Hand_E_edit/base_link` |
| localPos0 | (≈0, ≈0, **0.08316 m**) |
| localRot0 | cuaternión (w 0.5, x 0.5, y −0.5, z −0.5) ≈ 120° sobre (1,−1,−1)/√3 |
| localPos1 / localRot1 | (0,0,0) / identidad |
| breakForce / breakTorque | ≈ 3.4e38 (infinito) |

**Lectura correcta del offset de Sebas:** 83.16 mm a lo largo del +Z local de `wrist_3_link`, más una rotación de 120° que intercambia ejes. **Isaac rellenó esos números automáticamente cuando Sebas arrastró el gripper a ojo en el viewport.** No es una medición. Se parece al offset `wrist_3_link` → `tool0` de `ur_description` (≈ 82–92 mm), pero eso es coincidencia de un acomodo visual, no una verdad de referencia.

- **Dedos:** `Slider_1` y `Slider_2` son `PhysicsPrismaticJoint`. En un panel visto: Body0 = `base_link`, Body1 = `left_gripper`, eje Z. Las unidades de esos valores quedan sin verificar.
- **Action Graph** `/World/ActionGraph`: `on_playback_tick`, `ros2_context`, `ros2_publish_joint_state` (target `/World/ur3/base_link`), `ros2_subscribe_joint_state`, `articulation_controller` (target `/World/ur3/base_link`, controla **solo el UR3, no el gripper**), `isaac_read_world_pose` (prim `/World/ur3/wrist_3_link`) y `ros2_publish_odometry` (topic `/ur3/isaac_pose`, `chassisFrameId = wrist_3_link`, `odomFrameId = world`).

### 4.3 Manuales y notas

- **`Manual.pdf` (Julio, 8 sep 2026):** acceso a WSL2, portproxy, arranque de Isaac, habilitar `ros2.bridge`, prueba de reloj, importar `ur3.usd` y la Hand-E editada, reparentar con "Keep prim world transform when reparenting = Ask" (Keep, luego Inherit), y crear un FixedJoint entre `/World/ur3/wrist_3_link` y `/World/Robotiq_Hand_E_edit/base_link`. Se basa en un video de Hafeez Jimoh.
- **`manual.txt` (notas anteriores de Sebas):** método antiguo que editaba el Body1 de `wrist_3_joint`.
- **`telemetria_ur3.csv`:** 456 filas a 60 Hz, robot estático con articulaciones ≈ 0. Viene de una escena antigua, **no sirve para validar**.

### 4.4 Problemas que se detectaron en el trabajo de Sebas

1. **Marcos no comparables:** la pose de Isaac está en el marco del mundo; la de D-H está en el marco de la base del robot.
2. **Orden de articulaciones supuesto**, no emparejado por nombre.
3. **Pose y articulaciones no son simultáneas** (se leen en momentos distintos).
4. **Inestabilidad del vector de rotación** (cuaternión a eje-ángulo) cerca de 180°.
5. **Hack de descubrimiento del publicador** en `test_send_pose.py`.
6. **Sin gripper en la cadena D-H.**
7. **Lazo abierto:** el orquestador espera 4 s por pose sin confirmar que el robot llegó.
8. **Duplicación de código** entre las versiones D-H e Isaac.
9. **Offset del gripper a ojo** (sección 4.2).
10. **`HERNY.usd` sin FixedJoint ni Action Graph:** el gripper flota y caería bajo física.

---

## 5. Validación contra RoboDK (lo que importa para el gemelo)

### 5.1 Estación y gripper

- Estación: "ur3 + Hand-E gripper v2".
- **Problema inicial:** no se estaba usando el gripper oficial de RoboDK, que llegó con las pinzas cerradas. Se importó el oficial.
- Ítem del gripper: `'RobotiQ Hand-E Gripper'` (`ITEM_TYPE_ROBOT`).
- `setJoints([0.0])` = **cerrado**. Límite superior de la articulación (`jointLimits()`) = **50.0 mm** = abierto, coherente con la carrera real de la Hand-E.
- "Detalles de Sistema: RobotiQ Hand-E Gripper Base" respecto al UR3 (brida): **0, 0, 0, 0, 0, 0**. Montaje al ras, offset cero.
- Pose de prueba cargada en RoboDK: θ = (0, −90, −90, 0, 90, 0).

### 5.2 Medidas acordadas (desde la base del gripper, la cara que embona con `wrist_3`)

Todas a lo largo del eje de aproximación, sin componente lateral. El gripper está centrado en el eje de simetría de `wrist_3`.

| Estado | Medida | Qué es |
|---|---|---|
| Abierto (50 mm) | **98.8 mm** | Plano donde el robot ya puede agarrar un objeto |
| Cerrado | **145.8 mm** | Plano de las puntas J1 y J2, idéntico para ambas (simetría confirmada) |

**TCP = 0.1458 m** a lo largo del eje de aproximación desde la base del gripper. Los 98.8 mm son solo referencia de la zona de agarre abierta, **no** son el offset del TCP.

Observación abierta: no está reconstruida la causa por la que el plano de agarre abierto queda 47 mm antes que las puntas cerradas (puede ser profundidad de las almohadillas de los dedos). Conviene confirmar que ambos valores se midieron hasta el mismo plano de contacto antes de usar el de 98.8 mm para algo.

### 5.3 Estado del TCP en RoboDK

El TCP aún **no está aplicado** como TCP activo de la herramienta. Sigue definido en la base del gripper. En RoboDK, "Definir TCP" es un asistente de calibración por puntos y no un campo de entrada manual; para fijar el valor conocido se escribe la pose de la herramienta respecto a la brida (Pilotaje Cartesiano) o se agrega una herramienta sobre el mecanismo.

---

## 6. Diagnóstico del sistema de referencia en Isaac y propuesta

**Causa del desajuste:** el origen del gripper en Isaac (`/World/Robotiq_Hand_E_edit/base_link`, Translate = 0,0,0, idéntico al Xform padre) es el que se ve en el modelo, y Sebas lo acercó visualmente a la brida. RoboDK, en cambio, pone el marco del gripper exactamente en la cara de montaje.

**Hallazgo del prim `flange`:** `/World/ur3/wrist_3_link/flange` tiene Translate (0,0,0), Orient (−90, 0, −90), Scale (1,1,1). Es **solo una rotación**. Esto es coherente con la convención de `ur_description`, donde el offset geométrico `wrist_3_link` → `tool0` (≈ 0.0823–0.0922 m, rpy −π/2, 0, 0) queda absorbido en el origen de `wrist_3_link` en Isaac.

**Propuesta (reemplaza la unión de Sebas):**

- FixedJoint con **Body0 = `/World/ur3/wrist_3_link/flange`** y **Body1 = `/World/Robotiq_Hand_E_edit/base_link`**.
- Los cuatro campos locales (Local Pos 0, Local Rot 0, Local Pos 1, Local Rot 1) en **cero**.
- Joint Enabled; Break Force y Break Torque en infinito.
- Esto replica el montaje de RoboDK (0,0,0,0,0,0).

**Diferencia con el manual de Julio:** su manual monta en `wrist_3_link`; esta propuesta monta en `flange`. Se debe informar a Julio.

**TCP en Isaac:** un prim hijo del gripper a **0.1458 m** a lo largo del eje de aproximación (no necesariamente Z; ver pendientes).

---

## 7. Errores y correcciones registradas durante el análisis

- Se trató el FixedJoint de Sebas (83.16 mm) como verdad de referencia; se retractó al saberse que fue arrastrado a ojo.
- Se nombró un menú inexistente de RoboDK ("Editar Pose de Herramienta"); lo real es "Definir TCP" (asistente de 3 puntos).
- Se interpretó mal el panel "Herramienta con respecto a la brida" de RoboDK: muestra el offset fijo de la herramienta, no un jog.
- Se supuso que el origen de `base_link` no era verificable; la captura mostró Translate = (0,0,0).
- Se supuso que `flange` contenía el offset geométrico; la captura mostró rotación pura.
- Panel de unión mostrado: era `Slider_1` (dedo), no el montaje de la muñeca.
- No se pudo leer la ruta WSL directamente; se copió la carpeta al Escritorio.
- `pxr` no resolvió los payloads sin red, por lo que la geometría interna de UR3/gripper no se inspeccionó.
- WebFetch a docs.ros.org dio 403; se usó el diff de commit en GitLab de UTS para `ur_description`.

---

## 8. Pendientes (priorizados)

1. **Confirmar el eje de aproximación local** de `base_link` / `flange` en Isaac usando el gizmo en el viewport. No asumir Z.
2. **Rehacer el montaje desde cero** (importar UR3, importar gripper, FixedJoint vía `flange` con ceros, TCP). La guía pedagógica paso a paso está planeada en un chat aparte.
3. **Confirmar si el FixedJoint antiguo sigue en `copia`** o solo está colapsado en el árbol (no se encontró en su captura).
4. **Aplicar el TCP de 0.1458 m en RoboDK.**
5. **Comparación numérica RoboDK vs Isaac** en θ = (0, −90, −90, 0, 90, 0).
6. **Rehacer los Action Graphs desde cero** (Context, Subscribe/Publish JointState, Articulation Controller, Odometry de la brida y del nuevo prim TCP, por ejemplo `/ur3/tcp_pose`).
7. **Control del gripper por ROS** (`Slider_1` y `Slider_2`, rango 0–50 mm; unidades por verificar).
8. **Pose HOME** del conjunto UR3 + gripper.
9. **Puente MoveIt (IK) → `/joint_command`.**
10. **Informar a Julio** del cambio de Body0 a `flange`.
11. Corregir en el código de Sebas: marcos, emparejado de articulaciones por nombre, simultaneidad de lecturas y lazo abierto.
12. Campos de física del joint (estado, límites) no visibles en el panel Property; probar búsqueda por "limit"/"state" o Script Editor.

---

## 9. Reglas del proyecto

- No se delegan el diseño de funciones de recompensa ni la lógica central del RL: es el aprendizaje del investigador.
- No se inventa ninguna API de Isaac Sim/Lab que no esté verificada en documentación real, y se cita la fuente exacta.
- Convenciones de Isaac usadas: +X adelante, +Z arriba, cuaterniones en orden (w, x, y, z), grados en la interfaz y en USD.
