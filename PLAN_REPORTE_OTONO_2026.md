# Plan de Desarrollo: Reporte de Resultados — Semestre Otoño 2026

**Proyecto:** *Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac*  
**Institución:** Universidad Iberoamericana Ciudad de México (IBERO) — DEII / IMSC (Convocatoria Extraordinaria IA 2026)  
**Investigador Responsable:** Mtro. Julio Antonio Caballero Mora  
**Documento de referencia del protocolo:** `Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac.pdf`  
**Documentación base previa:** `docs/Manual.tex` / `docs/Manual.md` / `docs/Manual.pdf`

---

## 1. Instrucciones para Antigravity (Flujo entre Computadoras)

Este plan está diseñado para ejecutarse en **dos etapas complementarias** para garantizar que el reporte final combine **evidencia real ejecutada en Isaac Sim** con **redacción académica limpia**:

* **Etapa A — En la PC de Trabajo (donde corre NVIDIA Isaac Sim 6.2 + ROS 2 Humble):**
  > Dile a Antigravity: *"Lee `PLAN_REPORTE_OTONO_2026.md` y ejecuta la Etapa A (auditoría, recolección de evidencias y borrador de resultados técnicos)."*
  * **Qué hace:** Verifica si hay escenas o códigos locales más recientes que falten en el repo, valida la arquitectura real en ejecución, recolecta logs/métricas/evidencias de la prueba maestra de Pick & Place (`ur3_routine_pick.launch.py`), genera `docs/EVIDENCIAS_Y_RESULTADOS_TECNICOS.md` y hace `git push`.
* **Etapa B — Consolidación del Reporte Final (puede hacerse en la PC de Trabajo o en tu PC Personal):**
  > Dile a Antigravity: *"Lee `PLAN_REPORTE_OTONO_2026.md` y `docs/EVIDENCIAS_Y_RESULTADOS_TECNICOS.md` y ejecuta la Etapa B (redacción del Reporte Final de Resultados Otoño 2026)."*
  * **Qué hace:** Redacta el entregable final formal en **LaTeX** (`docs/Reporte_Resultados_Otono_2026.tex`, listo para compilar a PDF con formato IBERO) y en **Markdown** (`docs/Reporte_Resultados_Otono_2026.md`).

---

## 2. Reglas Editoriales Obligatorias para el Reporte Final

1. **Enfoque técnico y académico:** Redactar en tono formal de informe de investigación para la DINVP / IBERO (consistente con `docs/Manual.tex`).
2. **NO incluir detalles irrelevantes de logística interna:**
   * **No mencionar** herramientas de asistencia de desarrollo (como Antigravity).
   * **No extenderse** en la transición o migración entre computadoras; describir directamente **cómo funciona el sistema operativo actual** (arquitectura actual en Isaac Sim + ROS 2 Humble).
3. **Aprovechar el trabajo del Manual:** Integrar como base consolidada los avances ya documentados en `docs/Manual.tex` (montaje UR3 + Robotiq Hand-E, jerarquía USD, `FixedJoint`, verificación del puente ROS 2), actualizados al estado funcional vigente del sistema.
4. **Claridad total sobre el Aprendizaje por Refuerzo (RL):**
   * Dejar explícito y transparente que **el entrenamiento de Aprendizaje por Refuerzo (Etapas IV y V del protocolo) aún no ha comenzado**.
   * Enfatizar que **todo el ecosistema, gemelo digital, cinemática, manipulación y telemetría validados en Otoño 2026 constituyen la plataforma base lista** para iniciar inmediatamente el entrenamiento de políticas de RL en NVIDIA Isaac Lab para que el robot aprenda a ejecutar de forma autónoma la rutina de *pick and place*.
5. **Sección práctica para usuario nuevo:** Incluir una guía clara, reproducible y paso a paso para que cualquier investigador o estudiante nuevo pueda levantar Isaac Sim, abrir la escena, lanzar ROS 2 y ejecutar la prueba maestra de Pick & Place desde cero.

---

## 3. Estructura Objetivo del Reporte Final (`Reporte_Resultados_Otono_2026`)

1. **Portada y Ficha Técnica del Proyecto**
   * Título: *Reporte de Resultados — Semestre Otoño 2026: Gemelo Digital y Plataforma de Control para el Manipulador Colaborativo UR3 con Gripper Robotiq Hand-E en NVIDIA Isaac Sim*.
   * Alineación con la Convocatoria Extraordinaria de Investigación en IA (IBERO / DINVP).
2. **Resumen Ejecutivo y Estado frente al Cronograma del Protocolo**
   * Tabla comparativa de las **6 etapas del protocolo** (Etapas I, II y III completadas/validadas; Etapas IV y V preparadas para el siguiente periodo; Etapa VI en curso con este reporte de avance).
3. **Arquitectura Actual del Sistema**
   * Ecosistema de simulación y cómputo (NVIDIA Isaac Sim 6.2 sobre GPU NVIDIA RTX Pro 6000 Blackwell + ROS 2 Humble vía Pixi/RoboStack + comunicación FastDDS UDPv4).
   * Diagrama de arquitectura de comunicación entre **Isaac Sim** (escena USD, PhysX, extensión `isaacsim.ros2.bridge`, extensión personalizada `ur3.ros2.bridge_compat`) y **ROS 2 Humble** (paquete `ur3_control_system`).
4. **Desarrollo y Validación del Gemelo Digital (UR3 + Robotiq Hand-E)**
   * Integración del manipulador UR3 CB-Series y el efector final Robotiq Hand-E (apoyado en `docs/Manual.tex`: carga de assets USD, reemparentamiento, acoplamiento rígido mediante `FixedJoint` en `wrist_3_link` → `base_link`).
   * Configuración física de los dedos prismáticos (`Slider_1`, `Slider_2`) y mecanismo de sujeción controlada (*Surface Gripper*) para sostener el cubo sin aplastamiento ni inestabilidades en PhysX.
   * Evolución de la escena hasta la versión funcional validada (`UR3_GRIPPER_V13.usd` / versión *Collected*).
5. **Arquitectura de Software en ROS 2 (`ur3_control_system`) y Puente con Isaac Sim**
   * Explicación detallada de cada módulo y su función dentro del flujo de datos:
     * **Extensión en Isaac Sim (`ur3.ros2.bridge_compat`):** suscripción a `/joint_command`, escritura sobre `UsdPhysics.DriveAPI` con control de velocidad máxima suave (`22 deg/s`) y reinicio seguro en eventos `PLAY`/`STOP`.
     * **`ur3_joint_controller`:** traducción de consignas articulares `/ur3/target_angles_deg` (grados) a `/joint_command` (radianes, `JointState`).
     * **`ur3_ik_node`:** solver analítico de Cinemática Inversa (IK) del UR3 basado en parámetros Denavit-Hartenberg extendidos con el TCP del gripper (`d6 = 0.1650 m`), compensación de rotación de 180° en base y selección automática de la rama articular óptima de mínima distancia.
     * **`ur3_routine_pick`:** orquestador maestro de Pick & Place en **lazo cerrado sincronizado por retroalimentación articular** (`/joint_states`), con tolerancias de asentamiento y control interpolado de apertura/cierre de dedos (`/gripper_joint_states`).
     * **`ur3_trajectory_planner`:** planeador cartesiano `MoveL` con perfil polinomial quíntico suave a 50 Hz.
     * **`ur3_telemetry_streamer` / `ur3_telemetry_streamer_isaac`:** monitoreo de cinemática directa y pose en tiempo real a 50 Hz.
     * **Archivos `launch`:** énfasis en `ur3_routine_pick.launch.py` como lanzador integral de la demostración.
   * Tabla completa de tópicos ROS 2 (`/joint_states`, `/joint_command`, `/gripper_joint_states`, `/ur3/target_pose`, `/ur3/target_angles_deg`, `/ur3/isaac_pose`, `/clock`), tipos de mensaje y dirección del flujo.
6. **Prueba Maestra de Validación: Rutina Pick & Place con Cinemática Inversa**
   * Descripción del escenario de prueba (UR3 + Robotiq Hand-E + cubo objetivo en `[-0.30, 0.35]` + zona destino a 180° en `[0.30, -0.35]`).
   * Secuencia validada de 9 fases (apertura inicial → aproximación `Z=0.150 m` → descenso `Z=0.100 m` → cierre suave `0.025 → 0.004 m` con enganche controlado → elevación `Z=0.250 m` y tránsito en arco exterior → descenso de liberación `Z=0.130 m` → apertura suave → retiro seguro → retorno a `HOME`).
   * **Resultados cuantitativos y evidencias** (errores máximos articulares reportados por el orquestador en grados, tiempos por fase, estabilidad física del agarre y capturas de pantalla de la simulación).
7. **Guía de Reproducibilidad para un Usuario Nuevo**
   * Requisitos previos y estructura del repositorio.
   * Paso a paso exacto para lanzar Isaac Sim (`abrir_isaac_ros2.bat`), cargar la escena validada, abrir la terminal ROS 2 (`abrir_ros2.bat`), verificar `/joint_states` y ejecutar `ros2 launch ur3_control_system ur3_routine_pick.launch.py`.
   * Lista breve de verificación y solución de problemas comunes.
8. **Preparación para Aprendizaje por Refuerzo (RL) y Trabajo Futuro**
   * Declaración clara de estado: el entrenamiento con RL aún no inicia.
   * Inventario de activos ya validados que habilitan directamente las Etapas IV y V en NVIDIA Isaac Lab (gemelo digital validado físicamente, modelo de contacto y agarre del cubo, cinemática y espacio de trabajo verificados, telemetría de estados, rutina maestra de Pick & Place como *baseline* cinemático para diseñar funciones de recompensa y evaluar desempeño).
   * Próximos pasos concretos para el siguiente semestre (migración de la tarea a Isaac Lab, paralelización masiva en GPUs, diseño de *reward functions*, evaluación de convergencia y transferencia *Sim2Real*).
9. **Conclusiones y Referencias Bibliográficas**
   * Síntesis de logros de Otoño 2026 y referencias del protocolo original.

---

## 4. Tareas Detalladas por Etapa

### Etapa A — Ejecutar en la PC de Trabajo (Isaac Sim + ROS 2)
> **Nota importante:** Las capturas de pantalla y el video demostrativo de la rutina Pick & Place **ya están recolectados en la PC personal**, por lo que en la PC de trabajo **no hace falta tomar capturas de pantalla**. El enfoque aquí es el **escaneo técnico completo del sistema actual** y la **guía exacta de ejecución**.

- [x] **A.1 Escaneo integral del proyecto actual:** Inspeccionar todo lo que vive en la PC de trabajo (escenas `.usd` / carpetas `Collected_*`, extensión `ur3.ros2.bridge_compat`, paquete `ur3_control_system`, lanzadores `.bat`, `pixi.toml`, variables de entorno) y sincronizar al repo cualquier cambio o archivo de código/configuración que falte (sin subir binarios > 100 MB).
- [x] **A.2 Documentación precisa de cómo funciona el sistema hoy:** Explicar con base en el código y la escena real cómo opera la comunicación Isaac Sim 6.2 ↔ ROS 2 Humble (FastDDS), el ensamble UR3 + Robotiq Hand-E, el Action Graph, el control de los dedos y el *Surface Gripper*, los nodos ROS 2 (`joint_controller`, `ik_node`, `routine_pick`, `trajectory_planner`, `telemetry_streamer`) y todos los tópicos activos.
- [x] **A.3 Guía exacta de qué se requiere para probar la simulación:** Detallar paso a paso qué necesita un usuario nuevo para abrir Isaac Sim, cargar la escena correcta, levantar ROS 2, verificar comunicación y ejecutar la prueba maestra Pick & Place (`ur3_routine_pick.launch.py`), incluyendo requisitos previos y solución de fallas comunes.
- [x] **A.4 Evidencias de terminal (opcional pero recomendado):** Si es posible correr o revisar una ejecución de `ur3_routine_pick.launch.py`, incluir el log de salida real (errores máximos en grados por waypoint, `ros2 topic list`, `ros2 node list`).
- [x] **A.5 Generar el documento técnico y subirlo a GitHub:** Guardar todo lo anterior en `docs/EVIDENCIAS_Y_RESULTADOS_TECNICOS.md` y hacer `git add`, `git commit` y `git push origin main` para continuar la redacción del reporte final en la PC personal.

### Etapa B — Consolidación del Reporte Final (PC de Trabajo o PC Personal)
- [x] **B.1 Revisión integral:** Leer `docs/EVIDENCIAS_Y_RESULTADOS_TECNICOS.md`, `docs/Manual.tex` y el protocolo PDF.
- [x] **B.2 Redacción del entregable final:** Generar `docs/Reporte_Resultados_Otono_2026.tex` (formato académico IBERO listo para compilar a PDF con referencias a las figuras en `docs/evidencias/figuras/`) y `docs/Reporte_Resultados_Otono_2026.md`.
- [x] **B.3 Verificación final:** Comprobar que no se mencione logística interna ni herramientas de asistencia, que la guía de usuario nuevo sea 100% reproducible y que el alcance frente a RL quede redactado con precisión.
- [x] **B.4 Commit y push final** a `main`.
