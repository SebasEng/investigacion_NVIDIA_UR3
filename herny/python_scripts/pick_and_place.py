#!/usr/bin/env python3
"""
Script principal: Pick-and-Place del UR3 + Hand-E en Isaac Sim
"""

import rclpy
from rclpy.node import Node
from robot_controller import UR3Controller
import time

def wait_for_clock(timeout=10):
    """Espera a que el reloj de ROS2 esté disponible"""
    print("\n⏰ Esperando reloj de ROS2...")
    start = time.time()
    
    # Crear un nodo temporal solo para verificar el reloj
    class ClockWaiter(Node):
        def __init__(self):
            super().__init__('clock_waiter')
            self.clock_available = False
        
        def check_clock(self):
            # Si ROS2 se inicializó, el reloj debería estar disponible
            try:
                # Obtener el tiempo actual de ROS2
                now = self.get_clock().now()
                self.clock_available = True
                return True
            except:
                return False
    
    while time.time() - start < timeout:
        try:
            # Crear nodo y verificar
            waiter = ClockWaiter()
            if waiter.check_clock():
                print("  ✓ Reloj disponible\n")
                waiter.destroy_node()
                return True
            waiter.destroy_node()
        except:
            pass
        
        print("  ⏳ Reloj no disponible, esperando...")
        time.sleep(1)
    
    print("  ❌ Timeout esperando reloj\n")
    return False

def execute_pick_and_place(controller):
    """Ejecuta la secuencia completa de pick-and-place"""
    
    print("\n" + "="*60)
    print("INICIANDO PICK-AND-PLACE DEL UR3 + HAND-E")
    print("="*60 + "\n")
    
    try:
        print("[FASE 1] Inicialización...")
        controller.send_pose_by_name("HOME")
        print("  ✓ HOME completado\n")
        time.sleep(1)
        
        controller.send_pose_by_name("READY")
        print("  ✓ READY completado\n")
        time.sleep(1)
        
        print("[FASE 2] Aproximación al cubo...")
        controller.send_pose_by_name("PICK_APPROACH")
        print("  ✓ PICK_APPROACH completado\n")
        time.sleep(1)
        
        print("[FASE 3] Descenso hacia el cubo...")
        controller.send_pose_by_name("PICK_DOWN")
        print("  ✓ PICK_DOWN completado\n")
        time.sleep(0.5)
        
        print("[FASE 4] Agarrando el cubo...")
        controller.grasp()
        print("  ✓ GRIPPER CERRADO - Cubo agarrado\n")
        time.sleep(0.5)
        
        print("[FASE 5] Levantando el cubo...")
        controller.send_pose_by_name("PICK_UP")
        print("  ✓ PICK_UP completado\n")
        time.sleep(1)
        
        print("[FASE 6] Moviendo a zona de soltura...")
        controller.send_pose_by_name("PLACE_APPROACH")
        print("  ✓ PLACE_APPROACH completado\n")
        time.sleep(1)
        
        print("[FASE 7] Bajando para soltar...")
        controller.send_pose_by_name("PLACE_DOWN")
        print("  ✓ PLACE_DOWN completado\n")
        time.sleep(0.5)
        
        print("[FASE 8] Soltando el cubo...")
        controller.release()
        print("  ✓ GRIPPER ABIERTO - Cubo soltado\n")
        time.sleep(0.5)
        
        print("[FASE 9] Levantándose después de soltar...")
        controller.send_pose_by_name("PLACE_UP")
        print("  ✓ PLACE_UP completado\n")
        time.sleep(1)
        
        print("[FASE 10] Regresando a HOME...")
        controller.send_pose_by_name("HOME")
        print("  ✓ HOME completado\n")
        
        print("="*60)
        print("✓ PICK-AND-PLACE COMPLETADO EXITOSAMENTE")
        print("="*60 + "\n")
        
    except Exception as e:
        print(f"\n❌ ERROR durante pick-and-place: {e}\n")
        raise

def main():
    print("\n🚀 Inicializando ROS2...")
    rclpy.init()
    
    # Esperar al reloj
    if not wait_for_clock(timeout=15):
        print("❌ No se pudo conectar con Isaac Sim")
        print("   Verifica que Isaac Sim está ejecutándose en PLAY")
        print("   Y que FastDDS está configurado correctamente\n")
        rclpy.shutdown()
        return
    
    controller = UR3Controller()
    
    # Esperar a que el nodo esté listo
    time.sleep(1)
    
    try:
        print("📡 Publicando en topic: /joint_command\n")
        execute_pick_and_place(controller)
    except Exception as e:
        print(f"Excepción: {e}")
    finally:
        controller.destroy_node()
        rclpy.shutdown()
        print("ROS2 cerrado.\n")

if __name__ == '__main__':
    main()
