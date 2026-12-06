#!/bin/bash
#SBATCH --job-name=vbrm_feas
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=01:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 VBRM_MODE=est2 VBRM_CLEARANCES=0.0005:0.001:0.0015:0.002
python feasibility.py results/evalbase_nominal/rows.json results/evalbase_nominal/feasibility.json
