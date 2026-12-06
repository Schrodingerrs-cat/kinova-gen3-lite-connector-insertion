#!/bin/bash
# waits for res6/res6p/sa7 on turing, then runs held-out evals (seeds 100000+, same seeds for all) and prints results
SSH="ssh -o BatchMode=yes ajshah1@turing.wpi.edu"
q() { $SSH 'module load slurm >/dev/null 2>&1; squeue -h -u $USER -o %j' 2>/dev/null; }
until [ -z "$(q | grep -E 'vbrm_(res6|res6p|sa7)$')" ]; do sleep 60; done
echo "TRAININGS FINISHED"
$SSH "module load slurm >/dev/null 2>&1; cd ~/vbrm_insertion_rl/Sim/RL; CL=0.0005:0.001:0.002
sbatch --job-name=vbrm_ev_ibvs --export=ALL,MODE=residual,PT=none,N=192,TAG=ibvs,VBRM_CLEARANCES=\$CL turing/eval_rl.sbatch
sbatch --job-name=vbrm_ev_res6 --export=ALL,MODE=residual,PT=results/rl_res6/best.pt,N=192,TAG=res6,VBRM_CLEARANCES=\$CL turing/eval_rl.sbatch
sbatch --job-name=vbrm_ev_res6p --export=ALL,MODE=residual,PT=results/rl_res6p/best.pt,N=192,TAG=res6p,VBRM_ACTOR_OBS=priv,VBRM_CLEARANCES=\$CL turing/eval_rl.sbatch
sbatch --job-name=vbrm_ev_sa7 --export=ALL,MODE=standalone,PT=results/rl_sa7/best.pt,N=192,TAG=sa7,VBRM_CLEARANCES=\$CL turing/eval_rl.sbatch" 2>&1 | grep -v setlocale
sleep 30
until [ -z "$(q | grep -E 'vbrm_ev_')" ]; do sleep 30; done
echo "EVALS FINISHED"
for t in ibvs res6 res6p sa7; do echo "== held-out eval: $t"; $SSH "grep -E 'TOTAL' \$(ls -t ~/vbrm_insertion_rl/Sim/RL/logs/vbrm_ev_${t}_*.log | head -1)" 2>&1 | grep -v setlocale; done
