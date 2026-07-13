#!/bin/bash

while [ -n "$CONDA_PREFIX" ]; do
    conda deactivate 2>/dev/null || break
done

unset PYTHONPATH
unset CONDA_PREFIX
unset CONDA_DEFAULT_ENV
unset ROS_DISTRO
unset ROS_VERSION
unset ROS_PYTHON_VERSION
unset AMENT_PREFIX_PATH
unset COLCON_PREFIX_PATH
unset CMAKE_PREFIX_PATH

export PATH=/usr/local/miniconda3/condabin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

hash -r

echo "[CLEAN] python3=$(readlink -f $(which python3))"
echo "[CLEAN] PYTHONPATH=$PYTHONPATH"
echo "[CLEAN] PATH=$PATH"
