#!/usr/bin/env python3
"""
Script de auditoría del escenario USD.
Lee el archivo USD y genera un reporte detallado.
"""

import json
import os
from pathlib import Path

usd_path = "$HOME/mnt/Desktop/HERNY/UR3_Hand-E_twin_HERNY.usd"
usd_path_expanded = os.path.expandvars(usd_path)

print("=" * 80)
print("AUDITORÍA DEL ESCENARIO USD - UR3_Hand-E_twin_HERNY.usd")
print("=" * 80)

# Información del archivo
if os.path.exists(usd_path_expanded):
    stat = os.stat(usd_path_expanded)
    print(f"\n✓ ARCHIVO EXISTE")
    print(f"  Ruta: {usd_path_expanded}")
    print(f"  Tamaño: {stat.st_size / 1024:.2f} KB")
    print(f"  Modificado: {stat.st_mtime}")
else:
    print(f"\n✗ ARCHIVO NO ENCONTRADO: {usd_path_expanded}")
    exit(1)

# Leer el primer kilobyte para ver si está en texto o binario
with open(usd_path_expanded, 'rb') as f:
    header = f.read(100)
    is_text = header.startswith(b'#usda')
    is_binary = header.startswith(b'\xc0\xde\xab\xde')  # USD crate magic number

print(f"\n✓ FORMATO:")
if is_text:
    print(f"  Tipo: USDA (ASCII/Texto)")
elif is_binary:
    print(f"  Tipo: USD (Binario/Crate)")
    print(f"  Magic: {header[:4].hex()}")
else:
    print(f"  Tipo: DESCONOCIDO")

# Buscar strings clave en el archivo para identificar objetos
print(f"\n✓ OBJETOS IDENTIFICADOS (búsqueda en archivo):")

keywords = {
    "/World/ur3": "Robot UR3",
    "/World/Robotiq": "Gripper Robotiq Hand-E",
    "/World/cube": "Cubo de manipulación",
    "/World/ground": "Plataforma/Superficie",
    "/World/ActionGraph": "Grafo de acciones (ROS2)",
    "/World/tcp": "TCP (Tool Center Point)",
    "RigidBodyAPI": "Física - RigidBody",
    "CollisionAPI": "Física - Colisionador",
    "MassAPI": "Física - Masa",
    "PhysicsScene": "Escena de física",
    "PhysxSchema": "Configuración Physx",
}

found_objects = {}
try:
    with open(usd_path_expanded, 'rb') as f:
        content = f.read()
    
    for keyword, description in keywords.items():
        if keyword.encode() in content:
            found_objects[keyword] = description
            print(f"  ✓ {keyword}: {description}")
        else:
            print(f"  - {keyword}: NO ENCONTRADO")
except Exception as e:
    print(f"  Error al leer: {e}")

print(f"\n✓ OBJETOS ENCONTRADOS: {len(found_objects)}/{len(keywords)}")

print("\n" + "=" * 80)
print("PRÓXIMOS PASOS DE AUDITORÍA (requiere Isaac Sim Python API):")
print("=" * 80)
print("""
1. Expandir el árbol de objetos en Isaac Sim
2. Verificar la estructura de cada prim:
   - /World/ur3: Debe contener 6 juntas + gripper
   - /World/cube: RigidBodyAPI + CollisionAPI + MassAPI
   - /World/ground: CollisionAPI (estático)
   - /World/ActionGraph: Scripts que conectan ROS2

3. Validar configuración de física:
   - Masa del cubo: 0.1 kg (100 gramos)
   - Fricción: por defecto
   - Gravedad: 9.81 m/s²

4. Revisar ROS2 Bridge:
   - Topics: /joint_states, /joint_command
   - Articulation Root: /World/ur3/root_joint
   - Frame de TCP: /World/ur3/Robotiq_Hand_E/base_link/tcp
""")

print("\n✓ Auditoría de línea de comandos completada.")
print("  Próximo: Inspeccionar en Isaac Sim GUI")

