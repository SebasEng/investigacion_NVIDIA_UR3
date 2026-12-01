#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import numpy as np
import math

# Parámetros D-H estándar UR3 (metros)
d1 = 0.1519
a2 = -0.24365
a3 = -0.21325
d4 = 0.11235
d5 = 0.08535

# d6 original (0.0819 m) + extensión de gripper (0.0831 m = 83.1 mm)
d6 = 0.0819 + 0.0831  # 0.1650 m

class UR3IKNode(Node):
    def __init__(self):
        super().__init__('ur3_ik_node')
        
        self.sub_joints = self.create_subscription(
            JointState, 
            '/joint_states', 
            self.joints_cb, 
            10
        )
        
        self.sub_target_pose = self.create_subscription(
            PoseStamped, 
            '/ur3/target_pose', 
            self.target_pose_cb, 
            10
        )
        
        self.pub_target_joints = self.create_publisher(
            Float64MultiArray, 
            '/ur3/target_angles_deg', 
            10
        )
        
        self.current_joints_rad = None
        self.get_logger().info(f"Nodo UR3 IK inicializado con d6={d6*1000:.1f}mm y corrección 180° base.")

    def joints_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            self.current_joints_rad = list(msg.position[:6])

    def axis_angle_to_rot_matrix(self, rx, ry, rz):
        theta = math.sqrt(rx**2 + ry**2 + rz**2)
        if theta < 1e-7:
            return np.eye(3)
        kx, ky, kz = rx / theta, ry / theta, rz / theta
        K = np.array([
            [0.0, -kz, ky],
            [kz, 0.0, -kx],
            [-ky, kx, 0.0]
        ])
        R = np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * np.dot(K, K)
        return R

    def solve_ik_ur3(self, T06):
        solutions = []
        P06 = T06[0:3, 3]
        R06 = T06[0:3, 0:3]
        
        # 1. Centro de muñeca 5
        P05 = P06 - d6 * R06[:, 2]
        
        # 2. Theta 1
        psi = math.atan2(P05[1], P05[0])
        r_xy = math.hypot(P05[0], P05[1])
        
        if abs(d4 / r_xy) > 1.0:
            return solutions
            
        phi = math.acos(np.clip(d4 / r_xy, -1.0, 1.0))
        q1_opts = [psi + phi + math.pi / 2.0, psi - phi + math.pi / 2.0]
        
        for q1 in q1_opts:
            q1 = math.atan2(math.sin(q1), math.cos(q1))
            
            # 3. Theta 5
            term = (P06[0] * math.sin(q1) - P06[1] * math.cos(q1) - d4) / d6
            if abs(term) > 1.0:
                continue
            acos_term = math.acos(np.clip(term, -1.0, 1.0))
            q5_opts = [acos_term, -acos_term]
            
            for q5 in q5_opts:
                q5 = math.atan2(math.sin(q5), math.cos(q5))
                s1, c1 = math.sin(q1), math.cos(q1)
                s5 = math.sin(q5)
                
                # 4. Theta 6
                if abs(s5) < 1e-6:
                    q6 = 0.0
                else:
                    sin6 = (-R06[0, 1] * s1 + R06[1, 1] * c1) / s5
                    cos6 = (R06[0, 0] * s1 - R06[1, 0] * c1) / s5
                    q6 = math.atan2(sin6, cos6)
                
                T01 = np.array([
                    [c1, 0.0,  s1, 0.0],
                    [s1, 0.0, -c1, 0.0],
                    [0.0, 1.0, 0.0, d1],
                    [0.0, 0.0, 0.0, 1.0]
                ])
                T45 = np.array([
                    [math.cos(q5), 0.0, -math.sin(q5), 0.0],
                    [math.sin(q5), 0.0,  math.cos(q5), 0.0],
                    [0.0,         -1.0,  0.0,          d5],
                    [0.0,          0.0,  0.0,         1.0]
                ])
                T56 = np.array([
                    [math.cos(q6), -math.sin(q6), 0.0, 0.0],
                    [math.sin(q6),  math.cos(q6), 0.0, 0.0],
                    [0.0,          0.0,           1.0, d6],
                    [0.0,          0.0,           0.0, 1.0]
                ])
                
                T46 = np.dot(T45, T56)
                T16 = np.dot(np.linalg.inv(T01), T06)
                T14 = np.dot(T16, np.linalg.inv(T46))
                
                P14 = T14[0:3, 3]
                dist_sq = P14[0]**2 + P14[1]**2
                
                # 5. Theta 3
                cos3 = (dist_sq - a2**2 - a3**2) / (2.0 * a2 * a3)
                if abs(cos3) > 1.0:
                    continue
                
                sin3_opts = [math.sqrt(max(0.0, 1.0 - cos3**2)), -math.sqrt(max(0.0, 1.0 - cos3**2))]
                
                for sin3 in sin3_opts:
                    q3 = math.atan2(sin3, cos3)
                    
                    # 6. Theta 2
                    alpha = math.atan2(P14[1], P14[0])
                    beta = math.atan2(a3 * sin3, a2 + a3 * cos3)
                    q2 = math.atan2(math.sin(alpha - beta), math.cos(alpha - beta))
                    
                    # 7. Theta 4
                    q234 = math.atan2(T14[1, 0], T14[0, 0])
                    q4 = math.atan2(math.sin(q234 - q2 - q3), math.cos(q234 - q2 - q3))
                    
                    solutions.append([q1, q2, q3, q4, q5, q6])
                    
        return solutions

    def choose_best_solution(self, solutions):
        if not solutions:
            return None
        current = self.current_joints_rad if self.current_joints_rad is not None else [0.0]*6
        best_sol = None
        min_dist = float('inf')
        
        for sol in solutions:
            dist = 0.0
            adjusted_sol = []
            for q_curr, q_cand in zip(current, sol):
                diff = math.atan2(math.sin(q_cand - q_curr), math.cos(q_cand - q_curr))
                adjusted_sol.append(q_curr + diff)
                dist += diff**2
            
            if dist < min_dist:
                min_dist = dist
                best_sol = adjusted_sol
                
        return best_sol

    def target_pose_cb(self, msg: PoseStamped):
        # Conversión de coordenadas de Isaac Sim a cinemática UR3 (rotación 180° base)
        x_target = -msg.pose.position.x
        y_target = -msg.pose.position.y
        z_target = msg.pose.position.z

        rx = msg.pose.orientation.x
        ry = msg.pose.orientation.y
        rz = msg.pose.orientation.z

        R = self.axis_angle_to_rot_matrix(rx, ry, rz)
        
        # Compensación de rotación de 180° en Z
        R_rot180 = np.array([
            [-1.0,  0.0, 0.0],
            [ 0.0, -1.0, 0.0],
            [ 0.0,  0.0, 1.0]
        ])
        R_ur = np.dot(R_rot180, R)

        T06 = np.eye(4)
        T06[0:3, 0:3] = R_ur
        T06[0:3, 3] = [x_target, y_target, z_target]
        
        solutions = self.solve_ik_ur3(T06)
        
        if not solutions:
            self.get_logger().error(f"Punto inalcanzable con TCP extendido: [{msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}, {msg.pose.position.z:.3f}]")
            return
            
        best_rad = self.choose_best_solution(solutions)
        best_deg = [math.degrees(a) for a in best_rad]
        
        self.get_logger().info(f">> IK OK ({len(solutions)} ramas). Articulaciones:")
        self.get_logger().info(f"   [{', '.join(f'{d:.2f}°' for d in best_deg)}]")
        
        out_msg = Float64MultiArray()
        out_msg.data = best_deg
        self.pub_target_joints.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = UR3IKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
