#!/bin/bash
#SBATCH --nodes=1
#SBATCH --cpus-per-task=8
#SBATCH --mem=24G
#SBATCH --time=06:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python train_rl.py ${MODE:-residual} ${NAME:-res1} ${ITERS:-40} ${EPS:-64} ${WORKERS:-8} ${BC:-0}
