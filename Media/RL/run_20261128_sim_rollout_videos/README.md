# Sim rollout videos, 2026-11-28
Three views per frame: external (side/above) | plug-tip close-up | eye-in-hand camera (what the policy's marker features come from). Overlay: depth of the plug tip past the wall plane, lateral and tilt error to the socket. 20 fps = real time.

## What is recorded
12 episodes (held-out seeds 100000, 100001 per connector), recorded on turing with `Sim/RL/record_rollouts.py`, rendered locally from the saved full state (`Sim/RL/render_replay.py`, GL is not available on the turing CPU nodes).
- `videos/teacher_*`: privileged scripted planner (B0). 6/6 inserted.
- `videos/base_*`: DAgger student on the depth-normal perception estimate (`results/dagger_est2` on turing). 0/6 inserted on these seeds (consistent with its 14-16% held-out rate over 96 episodes; two episodes per connector is not a statistic).

## Later additions (same seeds, same layout)
- `videos/rlt1_*`: RLT residual iteration 1 on the weak base. 0/6. The plug presses on the wall face 5-8 mm beside the socket until the timeout (held-out: base 14/96, base+residual 2/96).
- `videos/baseE_*`: DAgger student trained from the observation-only teacher (camera estimate only), clearance 0.5 mm. 6/6 inserted (131-161 steps). Held-out over 192 episodes (4 clearances): 178/192 nominal, 175/192 with doubled hand-eye/joint/delay errors, 165/192 with doubled sensing noise, 179/192 with the wide board randomisation.

- `videos/rlt2_*`: RLT iteration 2 (residual +-0.1 on the strong base). 0/6 on the same seeds where `baseE_*` is 6/6: the plug is pressed on the wall face 6-8 mm beside the socket until the timeout; usb_100001 tips to 44 deg. Held-out paired result, 192 episodes: base only 178 (92.7%) vs base + residual 68 (35.4%), 10 unsafe stops.

## What the student failure looks like (first, weak student) (base_usb_100000)
It reaches the wall and hovers 5-8 mm short with about 1.3-1.5 mm lateral error (the cavity tolerance in the sim is 0.5 mm per side), then touches the wall face and drifts sideways to 4 mm. Tilt is fine (about 1 deg); the limit is lateral alignment accuracy from the camera estimate.

## Caveats
- Simulation only. Clearance (0.5 mm per side, no chamfer), marker placement (30 mm, 50 mm above the socket), depth/orientation noise and the board randomisation are assumptions (UNCALIBRATED). Nothing here is a hardware result.
- The marker squares are visual only; the policy sees the corner pixels computed from the same geometry, not the rendered image.
- `data/` holds the raw recorded states (npz); `checks/` holds frames used to inspect the renders.
