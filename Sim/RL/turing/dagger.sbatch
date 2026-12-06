#!/bin/bash
#SBATCH --job-name=vbrm_dagger
#SBATCH --nodes=1
#SBATCH --cpus-per-task=16
#SBATCH --mem=32G
#SBATCH --time=04:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VBRM_MODE=${MODE:-feat} VBRM_CLEAN=${CLEAN:-0}
python dagger.py ${NAME:-on} ${DRTRAIN:-1} ${ITERS:-6} ${EPS:-96} ${WORKERS:-16}
