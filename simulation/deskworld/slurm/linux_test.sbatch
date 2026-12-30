#!/bin/bash
# Does the simulator install, render and record on a Franklin GPU node? Works only in /tmp.
#SBATCH --job-name=desk-linux
#SBATCH --account=dastarrgrp
#SBATCH --partition=low
#SBATCH --constraint=gpu
#SBATCH --exclude=gpu-9-18
#SBATCH --time=0:45:00
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=10
#SBATCH --mem=40G
#SBATCH --gpus=1
#SBATCH --output=/tmp/desk-linux-%j.out
#SBATCH --error=/tmp/desk-linux-%j.err

source /etc/profile.d/modules.sh
module load rclone/1.65.1
STORE=ezgh:molin-colab/deskworld
WORK=$(mktemp -d /tmp/molinz-desk-$SLURM_JOB_ID.XXXX)
LOG=/tmp/desk-linux-$SLURM_JOB_ID
finish() {
    cat $LOG.out $LOG.err > $WORK/log.txt
    rclone copyto $WORK/log.txt $STORE/logs/linux-$SLURM_JOB_ID.txt
    rm -rf "$WORK" $LOG.out $LOG.err
}
trap finish EXIT
trap 'exit 143' TERM

export HOME=$WORK/home TMPDIR=$WORK/tmp MUJOCO_GL=egl RCLONE_CONFIG=/home/molinz/.config/rclone/rclone.conf
export UV_CACHE_DIR=$WORK/uv UV_PYTHON_INSTALL_DIR=$WORK/python OMP_NUM_THREADS=1
mkdir -p $HOME $TMPDIR $WORK/code
hostname; nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv
rclone copyto $STORE/code/code.tar.gz $WORK/code.tar.gz && tar -xzf $WORK/code.tar.gz -C $WORK/code
cd $WORK/code
python3 -m venv $WORK/boot && $WORK/boot/bin/pip -q install uv || exit 1
time $WORK/boot/bin/uv sync -q --managed-python --python 3.12 || exit 1
P=.venv/bin/python
$P - <<'PY'
import time
from deskworld.world import World
w = World()
t = time.time()
for _ in range(100): px = w.image("front", 640, 480)
print("render ok", px.mean().round(1), f"{100 / (time.time() - t):.0f} images/s at 640x480")
PY
time timeout 600 $P -m pytest -q tests/test_env.py
for n in 2 8; do
    echo "== recording with $n workers"
    time timeout 700 $P -m deskworld.record --hours 0.04 --out $WORK/data$n --workers $n
done
$P -m deskworld.record --replay $WORK/data8
$P -m deskworld.data $WORK/data8
rclone copyto $WORK/data8/contact_sheet.png $STORE/logs/linux-$SLURM_JOB_ID.png
