#!/bin/bash

# Leave conda environments if active
while [ -n "$CONDA_PREFIX" ]; do
    conda deactivate 2>/dev/null || break
done

# Remove Python pollution before loading ROS 2
unset PYTHONPATH
unset CONDA_PREFIX
unset CONDA_DEFAULT_ENV

# Keep a clean system PATH, but keep condabin so conda command is still available
export PATH=/usr/local/miniconda3/condabin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

hash -r

source /opt/ros/humble/setup.bash

if [ -f "$HOME/AtlasCar_Group4_ws/install/setup.bash" ]; then
    source "$HOME/AtlasCar_Group4_ws/install/setup.bash"
fi

echo "[ROS2] ROS_DISTRO=$ROS_DISTRO"
echo "[ROS2] python3=$(readlink -f $(which python3))"
echo "[ROS2] PYTHONPATH=$PYTHONPATH"
echo "[ROS2] LD_LIBRARY_PATH=$LD_LIBRARY_PATH"
