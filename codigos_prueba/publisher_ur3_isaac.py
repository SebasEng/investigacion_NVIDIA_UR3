# ==============================================================================
# ARCHIVO 1: publisher_ur3_isaac.py (Para ejecutar en Script Editor de Isaac Sim)
# Publica articulaciones en /joint_states y cinemática directa nativa en /ur3/ee_pose
# ==============================================================================

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Time
import omni.timeline
import omni.physx
from isaacsim.core.prims import Articulation, XFormPrim

# --- CONFIGURACIÓN ---
UR3_PRIM_PATH = "/World/ur3"
EE_PRIM_PATH = "/World/ur3/wrist_3_link"

if not rclpy.ok():
    rclpy.init()

timeline = omni.timeline.get_timeline_interface()
physx_interface = omni.physx.get_physx_interface()

class UR3FullTelemetryPublisher:
    def _init_(self):
        self.node = Node("isaac_ur3_full_pub")
        self.joint_pub = self.node.create_publisher(JointState, "/joint_states", 10)
        self.pose_pub = self.node.create_publisher(PoseStamped, "/ur3/ee_pose", 10)
        
        self.robot = None
        self.ee_prim = None
        self.sim_time = 0.0
        self.activo = False

    def on_physics_step(self, step_size):
        if not timeline.is_playing():
            self.activo = False
            self.sim_time = 0.0
            return

        if not self.activo:
            self.robot = Articulation(prim_paths_expr=UR3_PRIM_PATH)
            self.robot.initialize()
            self.joint_names = self.robot.dof_names
            
            self.ee_prim = XFormPrim(prim_paths_expr=EE_PRIM_PATH)
            self.ee_prim.initialize()
            
            self.sim_time = 0.0
            self.activo = True
            return

        self.sim_time += step_size

        # Timestamp determinista
        sec = int(self.sim_time)
        nanosec = int((self.sim_time - sec) * 1e9)
        ros_stamp = Time(sec=sec, nanosec=nanosec)

        # 1. Publicar Joint States
        msg_joint = JointState()
        msg_joint.header.stamp = ros_stamp
        msg_joint.header.frame_id = "ur3_base"
        msg_joint.name = self.joint_names
        msg_joint.position = self.robot.get_joint_positions()[0].tolist()
        msg_joint.velocity = self.robot.get_joint_velocities()[0].tolist()
        self.joint_pub.publish(msg_joint)

        # 2. Publicar Cinemática Directa calculada por Isaac Sim
        pos, rot = self.ee_prim.get_world_poses()
        
        msg_pose = PoseStamped()
        msg_pose.header.stamp = ros_stamp
        msg_pose.header.frame_id = "world"
        msg_pose.pose.position.x = float(pos[0][0])
        msg_pose.pose.position.y = float(pos[0][1])
        msg_pose.pose.position.z = float(pos[0][2])
        msg_pose.pose.orientation.w = float(rot[0][0])
        msg_pose.pose.orientation.x = float(rot[0][1])
        msg_pose.pose.orientation.y = float(rot[0][2])
        msg_pose.pose.orientation.z = float(rot[0][3])
        self.pose_pub.publish(msg_pose)

# Limpieza y registro
if "full_pub_instance" in globals() and globals()["full_pub_instance"] is not None:
    try:
        globals()["_sub_physx_full"].unsubscribe()
        globals()["full_pub_instance"].node.destroy_node()
    except Exception:
        pass

full_pub_instance = UR3FullTelemetryPublisher()
_sub_physx_full = physx_interface.subscribe_physics_step_events(full_pub_instance.on_physics_step)
print(">> Publicando /joint_states y Cinemática Directa en /ur3/ee_pose")