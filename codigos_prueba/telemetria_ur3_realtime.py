# ==============================================================================
# ARCHIVO: telemetria_ur3_realtime.py
# Monitor de Telemetria en Tiempo Real para UR3 en ROS 2
# Mide: Posicion y velocidad articular (deg, deg/s), Pose EE (mm, deg),
# Frecuencia real efectiva (Hz) y opcion de exportar a CSV.
# ==============================================================================

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
import math
import time
import csv
from datetime import datetime

SAMPLING_HZ = 50.0  # Frecuencia de muestreo objetivo (Hz)
ENABLE_CSV_LOG = True  # Cambiar a False si no se requiere guardar en archivo

class UR3TelemetryMonitor(Node):
    def __init__(self):
        super().__init__('ur3_telemetry_monitor')

        # Suscriptores
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        self.sub_pose = self.create_subscription(PoseStamped, '/ur3/ee_pose', self.pose_cb, 10)

        # Timer para muestreo periodico a frecuencia constante
        self.timer = self.create_timer(1.0 / SAMPLING_HZ, self.timer_cb)

        # Buffers y estados
        self.latest_joints = None
        self.latest_pose = None
        self.start_time = None
        self.last_sample_time = None
        self.sample_count = 0
        self.measured_fps = 0.0

        # Archivo CSV opcional para telemetria historica
        self.csv_file = None
        self.csv_writer = None
        if ENABLE_CSV_LOG:
            filename = f"telemetria_ur3_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            self.csv_file = open(filename, mode='w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            headers = [
                "Time(s)", "Freq(Hz)",
                "J1_pos(deg)", "J2_pos(deg)", "J3_pos(deg)", "J4_pos(deg)", "J5_pos(deg)", "J6_pos(deg)",
                "J1_vel(deg/s)", "J2_vel(deg/s)", "J3_vel(deg/s)", "J4_vel(deg/s)", "J5_vel(deg/s)", "J6_vel(deg/s)",
                "X(mm)", "Y(mm)", "Z(mm)", "Roll(deg)", "Pitch(deg)", "Yaw(deg)"
            ]
            self.csv_writer.writerow(headers)
            self.get_logger().info(f"Guardando telemetria en: {filename}")

        self.get_logger().info("Esperando mensajes de /joint_states y /ur3/ee_pose...")

    def joints_cb(self, msg: JointState):
        self.latest_joints = msg

    def pose_cb(self, msg: PoseStamped):
        self.latest_pose = msg

    def quaternion_to_euler(self, w, x, y, z):
        """Convierte cuaternion a angulos de Euler Roll, Pitch, Yaw en grados."""
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

    def timer_cb(self):
        if self.latest_joints is None or self.latest_pose is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        if self.start_time is None:
            self.start_time = now
            self.last_sample_time = now
            self._print_header()

        # Calculo de frecuencia real de actualizacion
        self.sample_count += 1
        dt = now - self.last_sample_time
        if dt >= 0.5:
            self.measured_fps = self.sample_count / dt
            self.sample_count = 0
            self.last_sample_time = now

        t_rel = now - self.start_time
        j_msg = self.latest_joints
        p_msg = self.latest_pose

        # 1. Telemetria de Articulaciones (Posicion y Velocidad)
        pos_deg = [math.degrees(p) for p in j_msg.position]
        while len(pos_deg) < 6:
            pos_deg.append(0.0)

        vel_deg = [math.degrees(v) for v in j_msg.velocity] if j_msg.velocity else [0.0] * 6
        while len(vel_deg) < 6:
            vel_deg.append(0.0)

        # 2. Telemetria Cartesiana de End-Effector (X, Y, Z en mm)
        px = p_msg.pose.position.x * 1000.0
        py = p_msg.pose.position.y * 1000.0
        pz = p_msg.pose.position.z * 1000.0

        # Orientacion Euler
        qw = p_msg.pose.orientation.w
        qx = p_msg.pose.orientation.x
        qy = p_msg.pose.orientation.y
        qz = p_msg.pose.orientation.z
        roll, pitch, yaw = self.quaternion_to_euler(qw, qx, qy, qz)

        # Impresion en terminal formateada
        print(
            f"{t_rel:6.2f}s | {self.measured_fps:4.1f} | "
            f"{pos_deg[0]:6.1f} {pos_deg[1]:6.1f} {pos_deg[2]:6.1f} {pos_deg[3]:6.1f} {pos_deg[4]:6.1f} {pos_deg[5]:6.1f} | "
            f"{vel_deg[0]:6.1f} {vel_deg[1]:6.1f} {vel_deg[2]:6.1f} {vel_deg[3]:6.1f} {vel_deg[4]:6.1f} {vel_deg[5]:6.1f} | "
            f"{px:7.1f} {py:7.1f} {pz:7.1f} | "
            f"{roll:6.1f}° {pitch:6.1f}° {yaw:6.1f}°"
        )

        # Registro en CSV si esta habilitado
        if self.csv_writer:
            row = [
                f"{t_rel:.4f}", f"{self.measured_fps:.2f}",
                *[f"{p:.2f}" for p in pos_deg[:6]],
                *[f"{v:.2f}" for v in vel_deg[:6]],
                f"{px:.2f}", f"{py:.2f}", f"{pz:.2f}",
                f"{roll:.2f}", f"{pitch:.2f}", f"{yaw:.2f}"
            ]
            self.csv_writer.writerow(row)

    def _print_header(self):
        print("=" * 175)
        print(
            f"{'Time':^7} | {'Hz':^4} | "
            f"{'Posiciones J1..J6 (deg)':^41} | "
            f"{'Velocidades J1..J6 (deg/s)':^41} | "
            f"{'Pose EE (mm)':^23} | "
            f"{'Orientacion (deg)':^22}"
        )
        print(
            f"{'(s)':^7} | {' ':^4} | "
            f"{'J1':^6} {'J2':^6} {'J3':^6} {'J4':^6} {'J5':^6} {'J6':^6} | "
            f"{'V1':^6} {'V2':^6} {'V3':^6} {'V4':^6} {'V5':^6} {'V6':^6} | "
            f"{'X':^7} {'Y':^7} {'Z':^7} | "
            f"{'Roll':^7} {'Pitch':^7} {'Yaw':^7}"
        )
        print("=" * 175)

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = UR3TelemetryMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n>> Telemetria finalizada por el usuario.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
