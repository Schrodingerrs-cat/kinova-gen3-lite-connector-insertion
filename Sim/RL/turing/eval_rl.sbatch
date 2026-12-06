#!/bin/bash
#SBATCH --job-name=vbrm_evalrl
#SBATCH --cpus-per-task=8
#SBATCH --mem=24G
#SBATCH --time=02:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python eval_rl.py ${MODE:-residual} ${PT:-none} ${N:-192} results/eval_${TAG:-x}.json
