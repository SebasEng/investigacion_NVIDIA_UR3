#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import time

# Rutina de poses articulares (grados) con INIT personalizada
POSES = {
    "INIT":           [-90.0, -90.0, -90.0, -90.0, 90.0, 0.0],
    "HOME":           [0.0, -90.0, 0.0, -90.0, 0.0, 0.0],
    "READY":          [0.0, -60.0, 90.0, -120.0, -90.0, 0.0],
    "PICK_APPROACH":  [45.0, -45.0, 75.0, -120.0, -90.0, 45.0],
    "PLACE_APPROACH": [-45.0, -50.0, 80.0, -120.0, -90.0, -45.0],
    "HOME_FINAL":     [0.0, -90.0, 0.0, -90.0, 0.0, 0.0]
}

class UR3OrchestratorIsaac(Node):
    def __init__(self):
        super().__init__('ur3_orchestrator_isaac')
        self.cmd_pub = self.create_publisher(Float64MultiArray, '/ur3/target_angles_deg', 10)

    def execute_pose(self, name: str):
        if name in POSES:
            msg = Float64MultiArray()
            msg.data = POSES[name]
            self.cmd_pub.publish(msg)

    def run_sequence(self):
        time.sleep(1.0)
        
        # Secuencia que arranca obligatoriamente en INIT
        secuencia = ["INIT", "HOME", "READY", "PICK_APPROACH", "PLACE_APPROACH", "HOME_FINAL"]

        for pose_name in secuencia:
            if not rclpy.ok():
                break
            self.execute_pose(pose_name)
            time.sleep(4.0)

def main(args=None):
    rclpy.init(args=args)
    orchestrator = UR3OrchestratorIsaac()
    try:
        orchestrator.run_sequence()
    except KeyboardInterrupt:
        pass
    finally:
        orchestrator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
