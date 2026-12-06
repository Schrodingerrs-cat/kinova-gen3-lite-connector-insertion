#!/bin/bash
#SBATCH --job-name=vbrm_ibvs
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=01:00:00
#SBATCH --array=0-7
#SBATCH --output=logs/%x_%A_%a.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1
python tests/run_ibvs.py ${EPISODES:-3} $((${SEED0:-300000} + SLURM_ARRAY_TASK_ID * 100)) ${OUT:-results/ibvs_smoke} ${WIRE:-}
