#!/bin/bash

# Load Ascend toolkit environment
source /usr/local/Ascend/ascend-toolkit/set_env.sh

# Optional: put current shell into Huawei usermemory cgroup if writable
if [ -w /sys/fs/cgroup/memory/usermemory/tasks ]; then
    echo $$ > /sys/fs/cgroup/memory/usermemory/tasks 2>/dev/null || true
fi

# Activate conda base if you really need it.
# If you have a specific inference env, replace "base" with that env name.
conda activate base

echo "[ASCEND] Ascend environment loaded"
echo "[ASCEND] CONDA_DEFAULT_ENV=$CONDA_DEFAULT_ENV"
echo "[ASCEND] python3=$(readlink -f $(which python3))"
echo "[ASCEND] PYTHONPATH=$PYTHONPATH"
echo "[ASCEND] LD_LIBRARY_PATH=$LD_LIBRARY_PATH"
