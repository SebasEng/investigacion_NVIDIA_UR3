import math
import os

import carb
import omni.ext
import omni.physx
import omni.timeline
import omni.usd
import rclpy
from pxr import UsdPhysics
from rclpy.node import Node
from sensor_msgs.msg import JointState

# Velocidad máxima articular en grados/segundo (más bajo = movimiento más suave y lento)
MAX_JOINT_SPEED_DEG_S = float(os.environ.get("UR3_MAX_DEG_PER_SEC", "22.0"))


class _UR3JointCommandBridgeNode(Node):
    def __init__(self):
        super().__init__("isaac_ur3_joint_cmd_bridge")
        self.sub = self.create_subscription(
            JointState, "/joint_command", self._cmd_cb, 10
        )
        self.timeline = omni.timeline.get_timeline_interface()
        self.usd_joint_attrs = {}
        self.current_targets_deg = {}
        self.goal_targets_deg = {}
        self.initialized = False
        self.has_received_cmd = False
        self._step_counter = 0

    def _cmd_cb(self, msg: JointState):
        if not self.timeline.is_playing() or not self.initialized:
            return
        if msg.name and msg.position:
            for name, pos_rad in zip(msg.name, msg.position):
                self.goal_targets_deg[name] = float(math.degrees(pos_rad))
            self.has_received_cmd = True

    def _find_usd_drives(self):
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return {}
        root = stage.GetPrimAtPath("/World/ur3")
        if not root or not root.IsValid():
            return {}

        found = {}
        stack = [root]
        while stack:
            prim = stack.pop()
            if prim.IsA(UsdPhysics.RevoluteJoint):
                drive = UsdPhysics.DriveAPI.Get(prim, "angular")
                if drive:
                    attr = drive.GetTargetPositionAttr()
                    if attr:
                        found[prim.GetName()] = attr
            stack.extend(prim.GetChildren())
        return found

    def reset_drives_to_zero(self):
        drives = self.usd_joint_attrs or self._find_usd_drives()
        for name, attr in drives.items():
            try:
                attr.Set(0.0)
            except Exception:
                pass
        self.current_targets_deg = {name: 0.0 for name in drives}
        self.goal_targets_deg = {}
        self.has_received_cmd = False
        self.initialized = False
        self._step_counter = 0

    def on_timeline_event(self, event):
        etype = event.type
        if etype == int(omni.timeline.TimelineEventType.STOP):
            self.reset_drives_to_zero()
            carb.log_info("[ur3.ros2.bridge_compat] Stop detectado: drives reiniciados a 0°.")
        elif etype == int(omni.timeline.TimelineEventType.PLAY):
            self.reset_drives_to_zero()
            # Vaciar mensajes viejos que pudieran haber quedado en cola
            for _ in range(10):
                try:
                    rclpy.spin_once(self, timeout_sec=0.0)
                except Exception:
                    break
            self.goal_targets_deg = {}
            self.has_received_cmd = False
            carb.log_info("[ur3.ros2.bridge_compat] Play detectado: robot listo en 0° esperando ROS 2.")

    def _init_usd_drives(self):
        found = self._find_usd_drives()
        if found:
            self.usd_joint_attrs = found
            for name, attr in found.items():
                attr.Set(0.0)
            self.current_targets_deg = {name: 0.0 for name in found}
            self.goal_targets_deg = {}
            self.has_received_cmd = False
            self.initialized = True
            carb.log_info(
                f"[ur3.ros2.bridge_compat] Conectado vía USD DriveAPI "
                f"({len(found)} joints, max_vel={MAX_JOINT_SPEED_DEG_S:.1f} deg/s)"
            )
            return True
        return False

    def on_physics_step(self, step_size: float):
        if not self.timeline.is_playing():
            return

        self._step_counter += 1
        if not self.initialized:
            if self._step_counter < 3:
                return
            if not self._init_usd_drives():
                return
            for _ in range(10):
                try:
                    rclpy.spin_once(self, timeout_sec=0.0)
                except Exception:
                    break
            self.goal_targets_deg = {}
            self.has_received_cmd = False
            return

        try:
            rclpy.spin_once(self, timeout_sec=0.0)
        except Exception as e:
            carb.log_warn(f"[ur3.ros2.bridge_compat] Error en spin_once: {e}")
            return

        if not self.has_received_cmd:
            return

        dt = max(0.001, min(float(step_size), 0.05))
        max_delta = MAX_JOINT_SPEED_DEG_S * dt

        for name, attr in self.usd_joint_attrs.items():
            goal = self.goal_targets_deg.get(name)
            if goal is None:
                continue
            curr = self.current_targets_deg.get(name, 0.0)
            diff = goal - curr
            if abs(diff) <= 1e-4:
                continue
            if abs(diff) <= max_delta:
                new_val = goal
            else:
                new_val = curr + math.copysign(max_delta, diff)
            self.current_targets_deg[name] = new_val
            attr.Set(float(new_val))


class UR3ROS2BridgeCompatExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        carb.log_info("[ur3.ros2.bridge_compat] Iniciando extensión puente UR3...")
        self._node = None
        self._physx_sub = None
        self._timeline_sub = None
        if not rclpy.ok():
            rclpy.init()
        self._node = _UR3JointCommandBridgeNode()
        physx_interface = omni.physx.get_physx_interface()
        self._physx_sub = physx_interface.subscribe_physics_step_events(
            self._node.on_physics_step
        )
        timeline = omni.timeline.get_timeline_interface()
        self._timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(
            self._node.on_timeline_event
        )
        carb.log_info(
            f"[ur3.ros2.bridge_compat] Extensión activa (max_vel={MAX_JOINT_SPEED_DEG_S:.1f} deg/s)."
        )

    def on_shutdown(self):
        carb.log_info("[ur3.ros2.bridge_compat] Deteniendo extensión puente UR3...")
        if self._node is not None:
            self._node.reset_drives_to_zero()
        self._physx_sub = None
        self._timeline_sub = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
