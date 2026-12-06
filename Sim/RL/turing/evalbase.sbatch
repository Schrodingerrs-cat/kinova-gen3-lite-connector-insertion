#!/bin/bash
#SBATCH --job-name=vbrm_evalbase
#SBATCH --cpus-per-task=8
#SBATCH --mem=24G
#SBATCH --time=02:00:00
#SBATCH --output=logs/%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh; conda activate vbrm_rl; cd ~/vbrm_insertion_rl/Sim/RL
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VBRM_MODE=est2 VBRM_CLEAN=0
python eval_base.py results/evalbase_${TAG:-nominal} ${BASE:-results/dagger_estE} ${N:-48} ${SCALE:-1.0} 8
