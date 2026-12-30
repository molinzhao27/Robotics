#!/bin/bash
# How fast does training run on 1, 2, 4... GPUs, and does it learn the same? Then thrown away.
#SBATCH --job-name=desk-speed
#SBATCH --account=dastarrgrp
#SBATCH --partition=low
#SBATCH --constraint=gpu
#SBATCH --exclude=gpu-9-18
#SBATCH --time=0:30:00
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=24
#SBATCH --mem=96G
#SBATCH --gpus=4
#SBATCH --output=/tmp/desk-speed-%j.out
#SBATCH --error=/tmp/desk-speed-%j.err

source /etc/profile.d/modules.sh
module load rclone/1.65.1
STORE=ezgh:molin-colab/deskworld
WORK=$(mktemp -d /tmp/molinz-desk-$SLURM_JOB_ID.XXXX)
LOG=/tmp/desk-speed-$SLURM_JOB_ID
finish() {
    cat $LOG.out $LOG.err > $WORK/log.txt
    rclone copyto $WORK/log.txt $STORE/logs/speed-$SLURM_JOB_ID.txt
    rm -rf "$WORK" $LOG.out $LOG.err
}
trap finish EXIT
trap 'exit 143' TERM

export HOME=$WORK/home TMPDIR=$WORK/tmp RCLONE_CONFIG=/home/molinz/.config/rclone/rclone.conf
export UV_CACHE_DIR=$WORK/uv UV_PYTHON_INSTALL_DIR=$WORK/python OMP_NUM_THREADS=1 NCCL_P2P_DISABLE=1
mkdir -p $HOME $TMPDIR $WORK/code
hostname; nvidia-smi --query-gpu=name,memory.total --format=csv,noheader
rclone copyto $STORE/code/code.tar.gz $WORK/code.tar.gz && tar -xzf $WORK/code.tar.gz -C $WORK/code
rclone copy $STORE/sample $WORK/sample --transfers 8
cd $WORK/code
python3 -m venv $WORK/boot && $WORK/boot/bin/pip -q install uv || exit 1
time $WORK/boot/bin/uv sync -q --group train --managed-python --python 3.12 || exit 1
GPUS=$(nvidia-smi -L | wc -l)
for (( n = 1; n <= GPUS; n *= 2 )); do
    echo "== $n GPUs, 64 desks together"
    .venv/bin/python -m deskworld.train $WORK/sample --out $WORK/on$n --gpus $n --batch 64 \
        --steps 200 --workers 5 --check-every 9999 --save-minutes 99
done
