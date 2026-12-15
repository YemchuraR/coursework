# Налаштування оточення курсового проєкту.
# Використання (з будь-якої папки): source <repo>/scripts/setup.sh

if [ -n "$ZSH_VERSION" ]; then
   SHELL_EXT=zsh
   SCRIPT_PATH="${(%):-%x}"
else
   SHELL_EXT=bash
   SCRIPT_PATH="${BASH_SOURCE[0]}"
fi

# Корінь репозиторію визначається відносно цього файлу, без абсолютних шляхів
COURSEWORK_DIR="$(cd "$(dirname "$SCRIPT_PATH")/.." && pwd)"
export COURSEWORK_DIR

# Воркспейс ArduPilot + Gazebo можна перевизначити: ARDU_WS=/шлях source ...
ARDU_WS=${ARDU_WS:-$HOME/ardu_ws}

export GZ_VERSION=harmonic
export PATH=/usr/lib/ccache:$PATH
export PATH=$PATH:$HOME/Micro-XRCE-DDS-Gen/scripts

source /opt/ros/humble/setup.$SHELL_EXT
source $ARDU_WS/install/setup.$SHELL_EXT

# Щоб Gazebo знаходив моделі за URI package://ardupilot_gazebo/
export SDF_PATH=$ARDU_WS/install/ardupilot_gazebo/share:$SDF_PATH
export GZ_SIM_RESOURCE_PATH=$ARDU_WS/install/ardupilot_gazebo/share:$GZ_SIM_RESOURCE_PATH

# sdformat_urdf (RViz RobotModel, robot_state_publisher) шукає вкладені моделі
# (package://ardupilot_gz_description/models/lidar_2d) лише в SDF_PATH, тому
# додаємо туди шляхи Gazebo, як це робить ardupilot_gz_bringup
export SDF_PATH=$SDF_PATH:$GZ_SIM_RESOURCE_PATH

# Збірка курсової (з'являється після colcon build у корені репозиторію)
if [ -f "$COURSEWORK_DIR/install/setup.$SHELL_EXT" ]; then
   source "$COURSEWORK_DIR/install/setup.$SHELL_EXT"
else
   echo "Пакет курсової ще не зібрано: cd $COURSEWORK_DIR && colcon build --symlink-install"
fi
