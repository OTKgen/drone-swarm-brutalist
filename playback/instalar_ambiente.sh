#!/usr/bin/env bash
set -e

echo "=== 1. Atualizando pacotes e configurando locale ==="
sudo apt update && sudo apt install -y locales curl software-properties-common unzip python3-pip
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

echo "=== 2. Adicionando repositório oficial do ROS 2 ==="
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update

echo "=== 3. Instalando ROS 2 + Gazebo + RViz2 ==="
if [ "$(lsb_release -cs)" = "noble" ]; then
    sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz
else
    sudo apt install -y ros-humble-desktop ros-humble-ros-gz
fi

echo "=== 4. Configurando .bashrc ==="
ROS_DISTRO_INSTALLED=$(ls /opt/ros | head -n 1)
if ! grep -q "source /opt/ros/$ROS_DISTRO_INSTALLED/setup.bash" ~/.bashrc; then
    echo "source /opt/ros/$ROS_DISTRO_INSTALLED/setup.bash" >> ~/.bashrc
fi

echo "=== Instalação concluída! Feche e abra o terminal ou rode: source ~/.bashrc ==="
