# Índice de Evidencias Visuales — Rutina Maestra Pick & Place (UR3 + Robotiq Hand-E)

Escena validada: `Collected_UR3_GRIPPER_V13/UR3_GRIPPER_V13.usd` en **NVIDIA Isaac Sim 6.2.0** (GPU NVIDIA RTX Pro 6000 Blackwell) controlada por **ROS 2 Humble** (`ros2 launch ur3_control_system ur3_routine_pick.launch.py`).

| # | Archivo | Descripción de la fase |
| :-: | :--- | :--- |
| 01 | `01_estado_inicial_home_y_topicos_ros2.png` | Estado inicial del UR3 + Robotiq Hand-E en `HOME`, cubo en posición de origen y verificación de tópicos activos en ROS 2 (`/gripper_joint_states`, `/joint_command`, `/joint_states`, `/ur3/isaac_pose`). |
| 02 | `02_aproximacion_y_descenso_al_cubo.png` | Lanzamiento de `ur3_routine_pick.launch.py` (`joint_controller`, `ik_node`, `routine_pick`); aproximación por IK analítica y descenso sobre el cubo con el gripper abierto. |
| 03 | `03_agarre_y_elevacion_del_cubo.png` | Cierre suave del Robotiq Hand-E con activación del *Surface Gripper* y elevación vertical controlada del cubo. |
| 04 | `04_transito_aereo_arco_1.png` | Tránsito aéreo en el primer waypoint del arco exterior manteniendo el cubo sujeto de forma estable. |
| 05 | `05_transito_aereo_arco_2.png` | Rotación de 180° por el segundo waypoint aéreo transportando el cubo hacia el lado opuesto del espacio de trabajo. |
| 06 | `06_descenso_en_zona_destino.png` | Llegada y descenso vertical en la zona de colocación (`PLACE`). |
| 07 | `07_liberacion_del_cubo_y_retiro.png` | Apertura suave del gripper, desactivación del *Surface Gripper*, liberación del cubo y retiro vertical seguro. |
| 08 | `08_retorno_home_rutina_completada.png` | Retorno completo del manipulador a `HOME` (`0°` en todas las articulaciones) con el cubo colocado en el destino final. |
