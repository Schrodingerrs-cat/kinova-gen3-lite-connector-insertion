#!/bin/bash
#SBATCH --job-name=vbrm_percep
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=00:40:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 VBRM_EST=${EST:-est}
python tests/test_perception.py ${EPS:-16} ${SEED0:-300000} ${SCALE:-1.0}
