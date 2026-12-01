#!/usr/bin/env python3
"""
Script para agregar un cubo y una plataforma al escenario de Isaac Sim.
Debe ejecutarse desde el Script Editor de Isaac Sim (Console tab).
"""

import omni.usd
from pxr import UsdGeom, Gf, UsdPhysics, PhysxSchema

# Obtener el contexto y stage actual
context = omni.usd.get_context()
stage = context.get_stage()

# Crear un XformPrim para el cubo (en la base del mundo)
cube_path = "/World/cube"
cube_xform = UsdGeom.Xform.Define(stage, cube_path)

# Configurar la posición y escala del cubo (40x40x40 mm)
cube_xform.AddTranslateOp().Set(Gf.Vec3f(0.0, 0.0, 0.2))  # Levantado 200mm del suelo
cube_xform.AddScaleOp().Set(Gf.Vec3f(1.0, 1.0, 1.0))

# Crear un Cube
cube_geom = UsdGeom.Cube.Define(stage, cube_path + "/geom")
cube_geom.GetSizeAttr().Set(0.04)  # 40 mm = 0.04 m

# Configurar material/color (gris)
cube_geom.GetDisplayColorAttr().Set([(0.5, 0.5, 0.5)])

# Agregar física al cubo
physx_cube = UsdPhysics.RigidBodyAPI.Apply(stage.GetPrimAtPath(cube_path))
mass = UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath(cube_path))
mass.GetMassAttr().Set(0.1)  # 100 gramos

# Crear colisionador para el cubo
collision = UsdPhysics.CollisionAPI.Apply(stage.GetPrimAtPath(cube_path + "/geom"))

# Crear una plataforma (plano de suelo)
ground_path = "/World/ground"
ground_xform = UsdGeom.Xform.Define(stage, ground_path)
ground_xform.AddTranslateOp().Set(Gf.Vec3f(0.0, 0.0, 0.0))

# Crear un Cube plano (muy bajo) para la plataforma
ground_geom = UsdGeom.Cube.Define(stage, ground_path + "/geom")
ground_geom.GetSizeAttr().Set(2.0)  # 2m x 2m

# Escalar en Z para hacerlo plano (0.01 m de grosor)
ground_xform.AddScaleOp().Set(Gf.Vec3f(1.0, 1.0, 0.005))

# Configurar el material de la plataforma (oscuro)
ground_geom.GetDisplayColorAttr().Set([(0.2, 0.2, 0.2)])

# Agregar física a la plataforma (estática)
ground_collision = UsdPhysics.CollisionAPI.Apply(stage.GetPrimAtPath(ground_path + "/geom"))

# Hacer la plataforma estática (sin RigidBodyAPI significa que es estática)
# Guardar los cambios
context.save_as_stage()

print("✓ Cubo (40x40x40 mm) agregado en /World/cube")
print("✓ Plataforma agregada en /World/ground")
print("✓ Cambios guardados")

