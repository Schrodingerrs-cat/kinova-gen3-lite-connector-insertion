#!/bin/bash
#SBATCH --job-name=vbrm_rlt
#SBATCH --nodes=1
#SBATCH --cpus-per-task=8
#SBATCH --mem=16G
#SBATCH --time=03:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VBRM_MODE=${MODE:-est2} VBRM_CLEAN=0 VBRM_FINALN=${FINALN:-96}
python rlt.py ${NAME:-rlt1} ${BASE:-results/dagger_est2} ${ROUNDS:-12} ${EPS:-64} ${WORKERS:-8}
