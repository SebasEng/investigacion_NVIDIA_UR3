#!/usr/bin/env bash
set -euo pipefail

echo "=================================================================="
echo "  Instalacion limpia de ROS 2 Humble + UR3 (PC Nueva - Opcion B)"
echo "=================================================================="

# 1. Locale UTF-8
sudo apt update && sudo apt install -y locales curl gnupg lsb-release git software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. Repositorio oficial de ROS 2 Humble (Ubuntu 22.04 Jammy)
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. Instalar ROS 2 Humble Desktop + herramientas de compilacion + paquetes clave de la PC antigua
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-humble-moveit \
  ros-humble-ur-robot-driver \
  ros-humble-ur-description \
  ros-humble-ur-controllers \
  ros-humble-ur-msgs \
  ros-humble-ur-dashboard-msgs \
  ros-humble-ur-client-library \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  ros-humble-tf2-tools

# 4. Habilitar systemd en /etc/wsl.conf (igual que la PC antigua)
if ! grep -q "systemd=true" /etc/wsl.conf 2>/dev/null; then
  echo -e "\n[boot]\nsystemd=true" | sudo tee -a /etc/wsl.conf > /dev/null
fi

# 5. Clonar el repositorio en filesystem nativo de WSL2 (mejor rendimiento I/O)
if [ ! -d "$HOME/investigacion_NVIDIA_UR3" ]; then
  git clone https://github.com/SebasEng/investigacion_NVIDIA_UR3.git "$HOME/investigacion_NVIDIA_UR3"
else
  echo "Repositorio ya existe en $HOME/investigacion_NVIDIA_UR3, actualizando..."
  git -C "$HOME/investigacion_NVIDIA_UR3" pull origin main
fi

# 6. Compilar el workspace ROS 2
cd "$HOME/investigacion_NVIDIA_UR3/ros2_ws"
set +u
source /opt/ros/humble/setup.bash
set -u
colcon build --symlink-install

# 7. Configurar ~/.bashrc
if ! grep -q "source /opt/ros/humble/setup.bash" "$HOME/.bashrc"; then
  echo "source /opt/ros/humble/setup.bash" >> "$HOME/.bashrc"
fi
if ! grep -q "investigacion_NVIDIA_UR3/ros2_ws/install/setup.bash" "$HOME/.bashrc"; then
  echo "source \$HOME/investigacion_NVIDIA_UR3/ros2_ws/install/setup.bash" >> "$HOME/.bashrc"
fi

echo "=================================================================="
echo "  Listo! Abre una nueva terminal de WSL2 o ejecuta:"
echo "  source ~/.bashrc && ros2 pkg list | grep ur3"
echo "=================================================================="
