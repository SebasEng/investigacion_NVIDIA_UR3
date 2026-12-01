"""
Configuración para Pick-and-Place del UR3 + Hand-E en Isaac Sim
"""

# Poses del UR3 (ángulos en grados)
POSES = {
    "HOME": [0, -90, 0, -90, 0, 0],
    "READY": [0, -60, 90, -120, -90, 0],
    "PICK_APPROACH": [45, -45, 75, -120, -90, 45],
    "PICK_DOWN": [45, -60, 80, -100, -90, 45],
    "GRIPPER_GRASP": [45, -60, 80, -100, -90, 45],
    "PICK_UP": [45, -45, 75, -120, -90, 45],
    "PLACE_APPROACH": [-45, -45, 75, -120, -90, -45],
    "PLACE_DOWN": [-45, -60, 80, -100, -90, -45],
    "GRIPPER_RELEASE": [-45, -60, 80, -100, -90, -45],
    "PLACE_UP": [-45, -45, 75, -120, -90, -45],
}

# Configuración ROS2
ROS_TOPICS = {
    "JOINT_COMMAND": "/joint_command",  # Topic directo (radianes)
    "JOINT_STATES": "/joint_states",
    "ISAAC_POSE": "/ur3/isaac_pose",
    "TARGET_ANGLES": "/ur3/target_angles_deg",
}

# Parámetros de tiempo (segundos)
TIMING = {
    "MOVE_DURATION": 4.0,
    "GRASP_DURATION": 1.0,
    "RELEASE_DURATION": 1.0,
}

# Configuración del gripper
GRIPPER = {
    "GRASP_VALUE": 0.0,
    "RELEASE_VALUE": 50.0,
}
