#!/bin/bash
# waits for the reward grid search (vbrm_gs_*) on turing and prints one comparison table
SSH="ssh -o BatchMode=yes ajshah1@turing.wpi.edu"
until [ -z "$($SSH 'module load slurm >/dev/null 2>&1; squeue -h -u $USER -o %j' 2>/dev/null | grep -E 'vbrm_gs_')" ]; do sleep 60; done
echo "GRID FINISHED"
for v in sparse lat latdepth latdepth_bonus keypoint time; do
  echo "== $v"; $SSH "grep -E '^\{' \$(ls -t ~/vbrm_insertion_rl/Sim/RL/logs/vbrm_gs_${v}_*.log | head -1) | python3 -c \"
import sys,json
rows=[json.loads(l) for l in sys.stdin]; rows=[d for d in rows if 'iter' in d]
v=[d['val_success'] for d in rows]; t=[d['train_success'] for d in rows]
print('val (of 32):',v); print('train (of 48):',t); print('mean val first 3: %.1f  last 5: %.1f | mean train first 3: %.1f last 5: %.1f'%(sum(v[:3])/3,sum(v[-5:])/5,sum(t[:3])/3,sum(t[-5:])/5))\"" 2>&1 | grep -v setlocale
done
