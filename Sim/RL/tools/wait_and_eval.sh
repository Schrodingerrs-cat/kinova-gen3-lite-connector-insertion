#!/bin/bash
# waits for the two RL trainings on turing, then runs the held-out evaluation (seeds 100000+) and prints everything
SSH="ssh -o BatchMode=yes ajshah1@turing.wpi.edu"
RES=${1:-res3}; SA=${2:-sa4}
until [ -z "$($SSH 'module load slurm >/dev/null 2>&1; squeue -h -u $USER -o %j' 2>/dev/null | grep -E "vbrm_($RES|$SA)\$")" ]; do sleep 60; done
echo "TRAININGS FINISHED"
$SSH "module load slurm >/dev/null 2>&1; cd ~/vbrm_insertion_rl/Sim/RL; CL=0.0005:0.001:0.002
sbatch --job-name=vbrm_ev_res --export=ALL,MODE=residual,PT=results/rl_$RES/best.pt,N=192,TAG=$RES,VBRM_CLEARANCES=\$CL turing/eval_rl.sbatch
sbatch --job-name=vbrm_ev_sa --export=ALL,MODE=standalone,PT=results/rl_$SA/best.pt,N=192,TAG=$SA,VBRM_CLEARANCES=\$CL turing/eval_rl.sbatch" 2>&1 | grep -v setlocale
sleep 30
until [ -z "$($SSH 'module load slurm >/dev/null 2>&1; squeue -h -u $USER -o %j' 2>/dev/null | grep -E 'vbrm_ev_')" ]; do sleep 30; done
echo "EVALS FINISHED"
for n in $RES $SA; do echo "== training curve $n (last 6 iterations)"; $SSH "grep -E '^\{' \$(ls -t ~/vbrm_insertion_rl/Sim/RL/logs/vbrm_${n}_*.log | head -1) | tail -6" 2>&1 | grep -v setlocale | cut -c1-200; done
for t in ibvs0 res sa; do echo "== held-out eval: $t"; $SSH "grep TOTAL ~/vbrm_insertion_rl/Sim/RL/logs/vbrm_ev_${t}_*.log" 2>&1 | grep -v setlocale; done
