@echo off
echo Iniciando Isaac Sim 6.2 con ROS 2 Humble Bridge + UR3 Compat...
set ROS_DISTRO=humble
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set ROS_DOMAIN_ID=0
set FASTDDS_BUILTIN_TRANSPORTS=UDPv4
set PATH=%PATH%;E:\isaacsim\exts\isaacsim.ros2.core\humble\lib

call E:\isaacsim\isaac-sim.bat --ext-folder "%~dp0isaac_exts" --enable isaacsim.ros2.bridge --enable ur3.ros2.bridge_compat
