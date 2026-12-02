# ==============================================================================
# bridge_ur3_isaac62.py (Ejecutar en Window -> Script Editor de Isaac Sim 6.2)
# Sustituye el nodo ArticulationController de OmniGraph (que tiene un bug en
# Isaac Sim 6.2-rc.14 con escenas creadas en 5.0) sin modificar tu archivo .usd.
# Escucha /joint_command desde ROS 2 y mueve directamente el UR3.
# ==============================================================================

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import omni.timeline
import omni.physx
from isaacsim.core.prims import Articulation

CANDIDATE_PATHS = ["/World/ur3/base_link", "/World/ur3"]

# Limpiar instancia previa si se vuelve a ejecutar el script
if "_ur3_bridge_sub" in globals() and _ur3_bridge_sub is not None:
    _ur3_bridge_sub = None
if "_ur3_bridge_node" in globals() and _ur3_bridge_node is not None:
    try:
        _ur3_bridge_node.destroy_node()
    except Exception:
        pass

if not rclpy.ok():
    rclpy.init()

timeline = omni.timeline.get_timeline_interface()
physx_interface = omni.physx.get_physx_interface()


class UR3JointCommandBridge(Node):
    def __init__(self):
        super().__init__("isaac_ur3_joint_cmd_bridge")
        self.sub = self.create_subscription(
            JointState, "/joint_command", self.cmd_cb, 10
        )
        self.robot = None
        self.dof_name_to_idx = {}
        self.latest_cmd = None
        self.initialized = False
        print("[UR3 Bridge 6.2] Listo. Dale Play en Isaac Sim y lanza ROS 2.")

    def cmd_cb(self, msg: JointState):
        if msg.name and msg.position:
            self.latest_cmd = (list(msg.name), list(msg.position))

    def _init_robot(self):
        for path in CANDIDATE_PATHS:
            try:
                art = Articulation(prim_paths_expr=path)
                art.initialize()
                if art.dof_names is not None and len(art.dof_names) > 0:
                    self.robot = art
                    self.dof_name_to_idx = {
                        name: i for i, name in enumerate(art.dof_names)
                    }
                    self.initialized = True
                    print(
                        f"[UR3 Bridge 6.2] Conectado a {path} "
                        f"({len(art.dof_names)} DOFs: {list(art.dof_names)})"
                    )
                    return
            except Exception as e:
                print(f"[UR3 Bridge 6.2] {path} no funcionó ({e}), probando siguiente...")

    def on_physics_step(self, step_size):
        if not timeline.is_playing():
            self.initialized = False
            self.robot = None
            return

        if not self.initialized:
            self._init_robot()
            if not self.initialized:
                return

        rclpy.spin_once(self, timeout_sec=0.0)

        if self.latest_cmd is not None:
            names, positions = self.latest_cmd
            self.latest_cmd = None
            indices = []
            targets = []
            for n, p in zip(names, positions):
                if n in self.dof_name_to_idx:
                    indices.append(self.dof_name_to_idx[n])
                    targets.append(float(p))
            if indices:
                pos_arr = np.array([targets], dtype=np.float32)
                self.robot.set_joint_position_targets(
                    positions=pos_arr, joint_indices=np.array(indices, dtype=np.int32)
                )


_ur3_bridge_node = UR3JointCommandBridge()
_ur3_bridge_sub = physx_interface.subscribe_physics_step_events(
    _ur3_bridge_node.on_physics_step
)
