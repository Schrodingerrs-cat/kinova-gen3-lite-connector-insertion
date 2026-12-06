#!/bin/bash
#SBATCH --job-name=vbrm_evalpol
#SBATCH --cpus-per-task=8
#SBATCH --mem=16G
#SBATCH --time=01:30:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VBRM_MODE=est2 VBRM_CLEAN=0 VBRM_CLEARANCE=${CLEAR:-0.0005}
python eval_policy.py results/clearance_${CLEAR:-0.0005} results/rlt_rlt1/actor.pt ${N:-96} 8
