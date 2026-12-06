#!/bin/bash
#SBATCH --job-name=vbrm_record
#SBATCH --cpus-per-task=2
#SBATCH --mem=8G
#SBATCH --time=01:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 VBRM_MODE=est2 VBRM_CLEAN=0
P=${POLICY:-teacher}; OUT=${OUT:-results/videos_data/teacher}
python record_rollouts.py "$P" "$OUT" usb:100000 usb:100001 jack:100000 jack:100001 ac:100000 ac:100001
