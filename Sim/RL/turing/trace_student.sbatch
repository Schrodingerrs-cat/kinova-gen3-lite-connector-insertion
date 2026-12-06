#!/bin/bash
#SBATCH --job-name=vbrm_tstud
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=00:20:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 VBRM_MODE=est2 VBRM_CLEARANCES=${CLR:-0.0005}
python tests/trace_student.py results/dagger_estE ${CONN:-auto} ${SEED:-100016} ${CLR:-0.0005}
