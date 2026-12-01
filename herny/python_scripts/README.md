# Pick-and-Place Scripts para UR3 + Hand-E en Isaac Sim

## Descripción

Scripts Python para ejecutar la secuencia de pick-and-place del brazo robótico UR3 con gripper Robotiq Hand-E en NVIDIA Isaac Sim.

**Proyecto:** Gemelo Digital y Aprendizaje por Refuerzo para Robótica Colaborativa (UR3) en NVIDIA Isaac  
**Fase:** III (Gemelo Digital) - Pasos 16.4 (Grasping) y 16.5 (Move + Release)

## Estructura

```
python_scripts/
├── __init__.py              # Paquete Python
├── config.py                # Configuración (poses, topics ROS, tiempos)
├── robot_controller.py      # Clase UR3Controller para comunicación ROS2
├── pick_and_place.py        # Script principal (ejecutable)
└── README.md                # Este archivo
```

## Requisitos

- **ROS2 Humble** (instalado en WSL2)
- **Isaac Sim 5.0** (ejecutándose en Windows)
- **FastDDS** (configurado entre Windows y WSL2)
- **Python 3.8+**
- **Paquete ROS2:** `rclpy`, `std_msgs`

## Cómo ejecutar

### Opción 1: Desde WSL2 (Recomendado)

```bash
# 1. Acceder a WSL2
wsl -d ROS2-Jammy

# 2. Navegar a la carpeta
cd /mnt/c/Users/InvestigacionNVIDIA/Desktop/HERNY/python_scripts

# 3. Agregar al PYTHONPATH
export PYTHONPATH="/mnt/c/Users/InvestigacionNVIDIA/Desktop/HERNY:${PYTHONPATH}"

# 4. Source ROS2
source /opt/ros/humble/setup.bash

# 5. Ejecutar pick-and-place
python3 pick_and_place.py
```

### Opción 2: Desde PowerShell de Windows

```powershell
# 1. Abrir PowerShell
# 2. Navegar a la carpeta
cd "C:\Users\InvestigacionNVIDIA\Desktop\HERNY\python_scripts"

# 3. Ejecutar con WSL
wsl -d ROS2-Jammy -e python3 -c "import sys; sys.path.insert(0, '/mnt/c/Users/InvestigacionNVIDIA/Desktop/HERNY'); exec(open('pick_and_place.py').read())"
```

## Flujo de ejecución

1. **Inicialización**: HOME → READY
2. **Aproximación**: READY → PICK_APPROACH
3. **Descenso**: PICK_APPROACH → PICK_DOWN
4. **Agarre**: Gripper cierra (GRASP)
5. **Levantamiento**: PICK_DOWN → PICK_UP
6. **Transporte**: PICK_UP → PLACE_APPROACH
7. **Descenso para soltar**: PLACE_APPROACH → PLACE_DOWN
8. **Soltura**: Gripper abre (RELEASE)
9. **Levantamiento final**: PLACE_DOWN → PLACE_UP
10. **Retorno**: PLACE_UP → HOME

## Configuración personalizable

Editar `config.py` para cambiar:

- **POSES**: Ángulos de cada posición (en grados)
- **ROS_TOPICS**: Topics de ROS2 para comunicación
- **TIMING**: Duración de movimientos (segundos)
- **GRIPPER**: Valores de agarre y soltura

## Troubleshooting

### Error: "No module named 'rclpy'"

```bash
source /opt/ros/humble/setup.bash
pip install rclpy
```

### Error: "Cannot connect to topic"

- Verificar que Isaac Sim está ejecutándose
- Verificar que FastDDS está configurado (puertos 7400, 7410, 9387)
- Verificar que el reloj de ROS2 está disponible

### El gripper no se mueve

Los scripts `config.py` solo publican poses de articulaciones. El control del gripper requiere:
- Publicar en un topic adicional del gripper (`/gripper_command` o similar)
- O controlar los sliders `Slider_1` y `Slider_2` desde Isaac Sim

## Próximos pasos

1. Implementar control del gripper via ROS2
2. Integración con MoveIt para cinemática inversa
3. Grabar dataset para entrenamiento de RL
4. Pasos 17+ (RL y análisis de convergencia)

## Autor

Hernán David Nuño Pineda  
Proyecto DINVP - Investigación NVIDIA Isaac  
Noviembre 2026
