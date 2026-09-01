# ==============================================================================
# ARCHIVO 2: stream_isaac_directo.py (Para ejecutar en la terminal de Ubuntu / WSL2)
# Muestrea a 50 Hz, sincroniza joints y pose cartesiana, e imprime en una tabla
# ==============================================================================

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
import math

SAMPLING_HZ = 50.0
DEADBAND_VEL_DEG = 0.5

class UR3IsaacDirectStream(Node):
    def _init_(self):
        super()._init_('ur3_isaac_direct_stream')
        
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        self.sub_pose = self.create_subscription(PoseStamped, '/ur3/ee_pose', self.pose_cb, 10)
        
        self.timer = self.create_timer(1.0 / SAMPLING_HZ, self.timer_cb)
        
        self.latest_joints = None
        self.latest_pose = None
        self.start_time = None

    def joints_cb(self, msg: JointState):
        self.latest_joints = msg

    def pose_cb(self, msg: PoseStamped):
        self.latest_pose = msg

    def quaternion_to_euler(self, w, x, y, z):
        # Roll (X)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (Y)
        sinp = 2 * (w * y - z * x)
        pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)

        # Yaw (Z)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

    def timer_cb(self):
        if self.latest_joints is None or self.latest_pose is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
            print("=" * 165)
            print(f"{'Time':^8} | {'J1(deg)':^8} {'J2(deg)':^8} {'J3(deg)':^8} {'J4(deg)':^8} {'J5(deg)':^8} {'J6(deg)':^8} | {'X (mm)':^9} {'Y (mm)':^9} {'Z (mm)':^9} | {'Roll(°)':^8} {'Pitch(°)':^8} {'Yaw(°)':^8}")
            print("=" * 165)

        t_rel = now - self.start_time
        j_msg = self.latest_joints
        p_msg = self.latest_pose

        # Articulaciones
        pos_deg = [math.degrees(p) for p in j_msg.position]
        while len(pos_deg) < 6: pos_deg.append(0.0)

        # Pose nativa de Isaac Sim
        px = p_msg.pose.position.x * 1000.0
        py = p_msg.pose.position.y * 1000.0
        pz = p_msg.pose.position.z * 1000.0
        
        qw = p_msg.pose.orientation.w
        qx = p_msg.pose.orientation.x
        qy = p_msg.pose.orientation.y
        qz = p_msg.pose.orientation.z
        roll, pitch, yaw = self.quaternion_to_euler(qw, qx, qy, qz)

        print(
            f"{t_rel:7.3f}s | "
            f"{pos_deg[0]:7.1f}° {pos_deg[1]:7.1f}° {pos_deg[2]:7.1f}° {pos_deg[3]:7.1f}° {pos_deg[4]:7.1f}° {pos_deg[5]:7.1f}° | "
            f"{px:8.1f}  {py:8.1f}  {pz:8.1f} | "
            f"{roll:7.1f}° {pitch:7.1f}° {yaw:7.1f}°"
        )

def main(args=None):
    rclpy.init(args=args)
    node = UR3IsaacDirectStream()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n>> Monitor finalizado.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if _name_ == '_main_':
    main()