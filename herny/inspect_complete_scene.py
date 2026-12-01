#!/usr/bin/env python3
"""
SCRIPT PARA INSPECCIONAR LA ESTRUCTURA COMPLETA DEL ESCENARIO EN ISAAC SIM
Ejecutar en: Window → Script Editor → Python tab → Copy/Paste → Run
"""

import omni.usd
from pxr import Usd, UsdPhysics, UsdGeom
import json

print("\n" + "="*80)
print("INSPECCIÓN COMPLETA DE ESCENARIO USD")
print("="*80)

context = omni.usd.get_context()
stage = context.get_stage()

if not stage:
    print("ERROR: No hay stage cargado en Isaac Sim")
    exit(1)

print(f"\n✓ Stage cargado: {context.get_stage_url()}")

# Función auxiliar para inspeccionar un prim
def inspect_prim(path, level=0):
    indent = "  " * level
    prim = stage.GetPrimAtPath(path)
    
    if not prim.IsValid():
        print(f"{indent}✗ {path} - NO VÁLIDO")
        return
    
    # Información básica
    prim_type = prim.GetTypeName()
    prim_name = prim.GetName()
    
    print(f"{indent}✓ {path}")
    print(f"{indent}  Type: {prim_type}")
    
    # APIs aplicadas
    apis = []
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        apis.append("RigidBodyAPI (dinámico)")
    if prim.HasAPI(UsdPhysics.CollisionAPI):
        apis.append("CollisionAPI")
    if prim.HasAPI(UsdPhysics.MassAPI):
        apis.append("MassAPI")
    
    if apis:
        print(f"{indent}  APIs: {', '.join(apis)}")
    
    # Propiedades de transformación
    xform = UsdGeom.Xformable(prim)
    if xform:
        ops = xform.GetOrderedXformOps()
        for op in ops:
            print(f"{indent}  Op: {op.GetOpName()} = {op.Get()}")
    
    # Propiedades de física (si existen)
    if prim.HasAttribute("physics:mass"):
        mass = prim.GetAttribute("physics:mass").Get()
        print(f"{indent}  Masa: {mass} kg")
    
    # Contar hijos
    children = prim.GetChildren()
    if children:
        print(f"{indent}  Hijos: {len(children)}")

# Inspeccionar objetos clave
print("\n" + "-"*80)
print("ESTRUCTURA DE OBJETOS")
print("-"*80)

objects_to_inspect = [
    "/World",
    "/World/ur3",
    "/World/Robotiq_Hand_E_edit",
    "/World/cube",
    "/World/ground",
    "/World/ActionGraph",
    "/World/PhysicsScene",
]

for obj_path in objects_to_inspect:
    inspect_prim(obj_path)
    print()

# Verificación de conectividad ROS2
print("-"*80)
print("CONFIGURACIÓN ROS2")
print("-"*80)

action_graph = stage.GetPrimAtPath("/World/ActionGraph")
if action_graph:
    print("✓ Action Graph existe")
    # Listar nodos del grafo (aproximado)
    for child in action_graph.GetChildren():
        print(f"  - Nodo: {child.GetName()}")
else:
    print("✗ Action Graph NO ENCONTRADO")

# Resumen final
print("\n" + "="*80)
print("RESUMEN DE VALIDACIÓN")
print("="*80)

checks = {
    "UR3 existe": stage.GetPrimAtPath("/World/ur3").IsValid(),
    "Gripper existe": stage.GetPrimAtPath("/World/Robotiq_Hand_E_edit").IsValid(),
    "Cubo existe": stage.GetPrimAtPath("/World/cube").IsValid(),
    "Plataforma existe": stage.GetPrimAtPath("/World/ground").IsValid(),
    "Action Graph existe": stage.GetPrimAtPath("/World/ActionGraph").IsValid(),
    "PhysicsScene existe": stage.GetPrimAtPath("/World/PhysicsScene").IsValid(),
}

passed = sum(1 for v in checks.values() if v)
total = len(checks)

for check_name, result in checks.items():
    symbol = "✓" if result else "✗"
    print(f"{symbol} {check_name}")

print(f"\n✓ TOTAL: {passed}/{total} verificaciones pasadas")

if passed == total:
    print("\n🎯 ESCENARIO VALIDADO CORRECTAMENTE")
    print("   Próximo paso: Pruebas de movimiento del cubo (Paso 16)")
else:
    print("\n⚠️ ALGUNAS VERIFICACIONES FALLARON")
    print("   Revisar los objetos faltantes")

print("\n" + "="*80 + "\n")

