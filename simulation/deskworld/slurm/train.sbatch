#!/bin/bash
# Train on Franklin. Works only in /tmp; data comes from EZGH, checkpoints and logs go there.
#
#   sbatch --gpus=1 slurm/train.sbatch NAME DATA [anything deskworld.train takes]
#   sbatch --gpus=8 --cpus-per-task=48 --mem=160G slurm/train.sbatch big data/20h --batch 128
#
# DATA is a folder under ezgh:molin-colab/deskworld. Uses every GPU it was given. When someone with
# priority takes the node, the job saves, goes back in the queue by itself and carries on.
#SBATCH --job-name=desk-train
#SBATCH --account=dastarrgrp
#SBATCH --partition=low
#SBATCH --constraint=gpu
#SBATCH --exclude=gpu-9-18
#SBATCH --requeue
#SBATCH --time=2-00:00:00
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=6
#SBATCH --mem=32G
#SBATCH --signal=B:TERM@120
#SBATCH --output=/tmp/desk-train-%j.out
#SBATCH --error=/tmp/desk-train-%j.err

NAME=${1:?a name for the run}; DATA=${2:?a data folder under deskworld/}; shift 2
source /etc/profile.d/modules.sh
module load rclone/1.65.1
STORE=ezgh:molin-colab/deskworld
WORK=$(mktemp -d /tmp/molinz-desk-$SLURM_JOB_ID.XXXX)
LOG=/tmp/desk-train-$SLURM_JOB_ID
finish() {
    cat $LOG.out $LOG.err > $WORK/log.txt
    rclone copyto $WORK/log.txt $STORE/logs/train-$NAME-$SLURM_JOB_ID-${SLURM_RESTART_COUNT:-0}.txt
    rm -rf "$WORK" $LOG.out $LOG.err
    # Interrupted, not cancelled: back in the queue. Quitting early could count as finished.
    if [ "$CODE" = 143 ]; then
        case "$(squeue -h -j $SLURM_JOB_ID -o %T)" in
            RUNNING|PREEMPTED) scontrol requeue $SLURM_JOB_ID ;;
        esac
    fi
}
CODE=0
trap finish EXIT
trap 'exit 143' TERM

export HOME=$WORK/home TMPDIR=$WORK/tmp RCLONE_CONFIG=/home/molinz/.config/rclone/rclone.conf
export UV_CACHE_DIR=$WORK/uv UV_PYTHON_INSTALL_DIR=$WORK/python OMP_NUM_THREADS=1
export NCCL_P2P_DISABLE=1  # GPUs talking to each other directly hangs on some of these nodes
mkdir -p $HOME $TMPDIR $WORK/code
hostname; nvidia-smi --query-gpu=name,memory.total --format=csv,noheader
GPUS=$(nvidia-smi -L | wc -l)
rclone copyto $STORE/code/code.tar.gz $WORK/code.tar.gz && tar -xzf $WORK/code.tar.gz -C $WORK/code || exit 1
rclone copy $STORE/$DATA $WORK/data --transfers 16 || exit 1
cd $WORK/code
python3 -m venv $WORK/boot && $WORK/boot/bin/pip -q install uv || exit 1
$WORK/boot/bin/uv sync -q --group train --managed-python --python 3.12 || exit 1
WORKERS=$(( SLURM_CPUS_PER_TASK / GPUS - 1 ))
.venv/bin/python -m deskworld.train $WORK/data --out $WORK/run --remote $STORE/runs/$NAME \
    --gpus $GPUS --workers $(( WORKERS > 0 ? WORKERS : 1 )) "$@" &
RUN=$!
trap 'kill -TERM $RUN' TERM  # let it save first
wait $RUN; CODE=$?
while kill -0 $RUN 2>/dev/null; do wait $RUN; CODE=$?; done
exit $CODE
