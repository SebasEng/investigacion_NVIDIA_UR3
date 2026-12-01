"""
Paquete Python para Pick-and-Place del UR3 + Hand-E en Isaac Sim
Paso 16.4 y 16.5 del proyecto DINVP
"""

from .robot_controller import UR3Controller

__version__ = "1.0.0"
__author__ = "Hernán Nuño"
__all__ = ["UR3Controller"]
