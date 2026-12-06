#!/bin/bash
#SBATCH --job-name=vbrm_tibvs
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=00:20:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1
python tests/trace_ibvs.py ${SEED:-300300} ${WIRE:-auto}
