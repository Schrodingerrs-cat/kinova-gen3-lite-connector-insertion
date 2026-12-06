#!/bin/bash
#SBATCH --job-name=vbrm_teacher
#SBATCH --nodes=1
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=02:00:00
#SBATCH --array=0-15
#SBATCH --output=logs/%x_%A_%a.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python tests/run_teacher.py ${EPISODES:-6} $((${SEED0:-5000} + SLURM_ARRAY_TASK_ID * 100)) ${OUT:-results/teacher} ${CONN:-}
