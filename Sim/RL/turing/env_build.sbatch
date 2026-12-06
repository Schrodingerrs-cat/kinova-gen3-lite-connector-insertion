#!/bin/bash
#SBATCH --job-name=vbrm_env
#SBATCH --nodes=1
#SBATCH --cpus-per-task=4
#SBATCH --mem=16G
#SBATCH --time=01:00:00
#SBATCH --output=%x_%j.log
source ~/miniconda3/etc/profile.d/conda.sh
conda create -y -n vbrm_rl python=3.10 && conda activate vbrm_rl && \
pip install "mujoco>=3.2" numpy scipy trimesh gymnasium matplotlib imageio && \
pip install torch==2.5.1 --index-url https://download.pytorch.org/whl/cpu && \
python -c "import mujoco,torch,scipy;print('ENV_OK',mujoco.__version__,torch.__version__)" || echo ENV_FAILED
