#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]

# --- PUNTOS Y COTAS ESPACIALES ---
PICK_X = -0.30
PICK_Y = 0.35
Z_APPROACH = 0.150   # Cota de aproximación y retiro (15 cm)
DELTA_Z = 0.050      # Descenso de 5 cm
Z_GRASP = Z_APPROACH - DELTA_Z  # Cota de sujeción: 0.100 m
Z_PLACE = 0.130      # Cota de liberación (3 cm más arriba para no chocar con el piso)

# Posición Home articular (grados)
HOME_ANGLES_DEG = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# Cota elevada de tránsito aéreo
Z_SAFE_TRANSIT = 0.250

# Destino a 180°
PLACE_X = 0.30
PLACE_Y = -0.35

# Waypoints intermedios en arco exterior
WP_TRANSIT_1 = [0.00, 0.42, Z_SAFE_TRANSIT]
WP_TRANSIT_2 = [0.40, 0.00, Z_SAFE_TRANSIT]
WP_PLACE_HIGH = [PLACE_X, PLACE_Y, Z_SAFE_TRANSIT]

# Orientación Euler (muñeca hacia abajo)
ROT_RX = 3.140
ROT_RY = 0.0
ROT_RZ = 0.0

# Posiciones de los sliders Hand-E
GRIPPER_OPEN = 0.025   # > 0.005 -> Compare da False -> Surface Gripper liberado
GRIPPER_CLOSE = 0.004  # < 0.005 -> activa Surface Gripper sin aplastar el cubo


class UR3RoutinePickAndPlace(Node):
    def __init__(self):
        super().__init__('ur3_routine_pick')

        self.pose_pub = self.create_publisher(PoseStamped, '/ur3/target_pose', 10)
        self.angles_pub = self.create_publisher(Float64MultiArray, '/ur3/target_angles_deg', 10)
        self.gripper_pub = self.create_publisher(JointState, '/gripper_joint_states', 10)

        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10
        )
        self.target_sub = self.create_subscription(
            Float64MultiArray, '/ur3/target_angles_deg', self._target_cb, 10
        )

        self.current_joints_deg = {}
        self.target_joints_deg = None
        self.current_gripper_pos = GRIPPER_OPEN

        self.get_logger().info(
            'Orquestador Pick & Place sincronizado por posición articular iniciado.'
        )

    def _joint_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in JOINT_NAMES:
                self.current_joints_deg[name] = math.degrees(pos)

    def _target_cb(self, msg: Float64MultiArray):
        if len(msg.data) == 6:
            self.target_joints_deg = [float(a) for a in msg.data]

    def _spin_sleep(self, seconds: float):
        end_t = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end_t:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send_pose_and_wait(
        self,
        x,
        y,
        z,
        rx=ROT_RX,
        ry=ROT_RY,
        rz=ROT_RZ,
        tol_deg=2.5,
        settle_s=0.35,
        timeout_s=15.0,
    ):
        self.target_joints_deg = None

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.x = float(rx)
        msg.pose.orientation.y = float(ry)
        msg.pose.orientation.z = float(rz)
        msg.pose.orientation.w = 1.0

        self.get_logger().info(f'Target Pose -> [{x:.3f}, {y:.3f}, {z:.3f}]')
        self.pose_pub.publish(msg)

        start_t = time.monotonic()
        settled_since = None
        last_err = None

        while rclpy.ok() and (time.monotonic() - start_t) < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.target_joints_deg is None or len(self.current_joints_deg) < 6:
                continue

            errors = [
                abs(self.current_joints_deg[name] - target)
                for name, target in zip(JOINT_NAMES, self.target_joints_deg)
            ]
            max_err = max(errors)
            last_err = max_err

            if max_err <= tol_deg:
                if settled_since is None:
                    settled_since = time.monotonic()
                elif (time.monotonic() - settled_since) >= settle_s:
                    self.get_logger().info(
                        f'  -> Posición alcanzada (error máx: {max_err:.2f}°)'
                    )
                    return True
            else:
                settled_since = None

        self.get_logger().warn(
            f'  -> Timeout esperando posición [{x:.3f}, {y:.3f}, {z:.3f}] '
            f'(error máx: {last_err if last_err is not None else "N/A"})'
        )
        return False

    def set_gripper(self, pos, duration_s=1.5, wait_s=0.8):
        start_pos = float(self.current_gripper_pos)
        target_pos = float(pos)
        estado = 'CERRANDO / ENGANCHE' if target_pos < 0.005 else 'ABRIENDO / LIBERACION'
        self.get_logger().info(
            f'Sliders {start_pos:.4f} -> {target_pos:.4f} m en {duration_s:.1f}s ({estado})'
        )

        steps = max(1, int(duration_s * 20))
        dt = duration_s / steps
        for i in range(1, steps + 1):
            if not rclpy.ok():
                break
            alpha = i / steps
            interp = start_pos + (target_pos - start_pos) * alpha
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = ['Slider_1', 'Slider_2']
            msg.position = [float(interp), float(interp)]
            self.gripper_pub.publish(msg)
            self._spin_sleep(dt)

        self.current_gripper_pos = target_pos
        if wait_s > 0:
            self._spin_sleep(wait_s)

    def run_routine(self):
        # Esperar a que lleguen los primeros /joint_states y se conecten los nodos
        self.get_logger().info('Esperando /joint_states de Isaac Sim...')
        self._spin_sleep(2.0)

        # 1. Abrir dedos antes de acercarse
        self.set_gripper(GRIPPER_OPEN, duration_s=0.5, wait_s=0.5)

        # 2. Aproximación superior al cubo
        self.send_pose_and_wait(PICK_X, PICK_Y, Z_APPROACH)

        # 3. Descenso de 5 cm a la cota del cubo (espera a llegar antes de cerrar)
        self.send_pose_and_wait(PICK_X, PICK_Y, Z_GRASP, tol_deg=1.5, settle_s=0.5)

        # 4. Cerrar dedos suavemente (activa automáticamente el Surface Gripper)
        self.set_gripper(GRIPPER_CLOSE, duration_s=1.8, wait_s=1.0)

        # 5. Elevación vertical y tránsito en arco 180°
        self.send_pose_and_wait(PICK_X, PICK_Y, Z_SAFE_TRANSIT)
        self.send_pose_and_wait(WP_TRANSIT_1[0], WP_TRANSIT_1[1], WP_TRANSIT_1[2])
        self.send_pose_and_wait(WP_TRANSIT_2[0], WP_TRANSIT_2[1], WP_TRANSIT_2[2])
        self.send_pose_and_wait(WP_PLACE_HIGH[0], WP_PLACE_HIGH[1], WP_PLACE_HIGH[2])

        # 6. Descenso en destino (un poco más arriba para evitar choque con el piso)
        self.send_pose_and_wait(PLACE_X, PLACE_Y, Z_PLACE, tol_deg=1.5, settle_s=0.5)

        # 7. Abrir dedos suavemente (apaga Surface Gripper y suelta el cubo)
        self.set_gripper(GRIPPER_OPEN, duration_s=1.8, wait_s=1.0)

        # 8. Retiro seguro vertical
        self.send_pose_and_wait(PLACE_X, PLACE_Y, Z_SAFE_TRANSIT)

        # 9. Regresar a posición Home (0° en todas las articulaciones)
        self.go_home_and_wait()

        self.get_logger().info('=== Tarea Pick & Place completada y robot en Home ===')

    def go_home_and_wait(self, tol_deg=2.5, settle_s=0.35, timeout_s=20.0):
        self.get_logger().info(f'Regresando a Home -> {HOME_ANGLES_DEG}°')
        msg = Float64MultiArray()
        msg.data = [float(a) for a in HOME_ANGLES_DEG]
        self.target_joints_deg = list(HOME_ANGLES_DEG)
        self.angles_pub.publish(msg)

        start_t = time.monotonic()
        settled_since = None
        last_err = None

        while rclpy.ok() and (time.monotonic() - start_t) < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.current_joints_deg) < 6:
                continue
            errors = [
                abs(self.current_joints_deg[name] - target)
                for name, target in zip(JOINT_NAMES, HOME_ANGLES_DEG)
            ]
            max_err = max(errors)
            last_err = max_err
            if max_err <= tol_deg:
                if settled_since is None:
                    settled_since = time.monotonic()
                elif (time.monotonic() - settled_since) >= settle_s:
                    self.get_logger().info(
                        f'  -> Home alcanzado (error máx: {max_err:.2f}°)'
                    )
                    return True
            else:
                settled_since = None

        self.get_logger().warn(
            f'  -> Timeout regresando a Home (error máx: {last_err if last_err is not None else "N/A"})'
        )
        return False


def main(args=None):
    rclpy.init(args=args)
    orchestrator = UR3RoutinePickAndPlace()
    try:
        orchestrator.run_routine()
        rclpy.spin(orchestrator)
    except KeyboardInterrupt:
        pass
    finally:
        orchestrator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
