# System Integration (paper section, draft)

> Draft for the IEEE paper. Written from the logged runs of 2026-12-01 to 2026-12-06 and the final active workflow.
> Every number is traceable in `integration_verification_appendix_INTERNAL.md` (internal only, not for the paper).
> Items the logged data cannot support are listed in Section 9 (missing information).

---

## V. SYSTEM INTEGRATION

### A. System Architecture

The system consists of a 6-DoF Kinova Gen3 Lite arm with a two-finger parallel gripper and a wrist-mounted (eye-in-hand) Intel RealSense D405 RGB-D camera. Three colour-coded cable connectors (USB-A, 3.5 mm audio, and a power connector) lie in a fixed cradle on the work surface. A board carrying the three matching sockets is fixed in the workspace, with one ArUco marker of known printed size (30 mm) beside each socket. All subsystems share one robot base frame, one hand-eye calibration between the flange and the camera, and the same camera, so a measurement made by one subsystem is expressed directly in the frame used by the next.

The task is carried out by four functional subsystems that run in sequence and share the camera and the arm:

1. **Perception and localisation.** A coloured sticker on each connector's housing identifies which cable it is and where it lies. The arm visits a fixed set of scan poses; the colour-segmented depth data from all views are registered and merged, and the sticker cluster above the table plane gives a coarse position for the requested cable. Three close views taken above that position refine the estimate.
2. **Grasp planning and execution.** From the close views a grasp on the connector housing is planned by a search over jaw position, jaw orientation and closing depth with antipodal-contact, finger-collision and opening-width constraints. The arm executes a top-down approach, closes the gripper and lifts.
3. **Grasp-to-socket transition.** The held connector is verified with the wrist camera, the arm moves to a fixed post-grasp pose that places the connector in front of the board, and the socket corresponding to the grasped cable is selected.
4. **Visual servoing and insertion.** An image-based visual servo (IBVS) drives the marker of the selected socket to reference image features taught for that socket, in three stages (pre-insertion, entrance, seated). Contact is detected from the arm's failure to follow commanded motion. At the taught depth the gripper is released, the arm backs out, and the gripper is opened fully.

**Information flow.** Perception passes a single quantity to grasping: the cable identity and a three-dimensional position. Grasping passes to the servo the identity of the cable that was grasped, which selects the socket marker and the stored image references, together with an in-hand measurement made at the post-grasp pose (the in-plane position of the connector between the fingertips), which shifts the entrance goal. The servo returns an outcome class and stops, and a sequencer decides on the next action. The cable that was grasped, not the cable that was requested, determines which socket is approached.

**Shared hardware and calibration.** The camera intrinsics and the flange-to-camera transform are common to all stages; scan poses, the home pose and the post-grasp pose are stored joint configurations; the socket references are image-space quantities (marker centre and apparent size) taught once per socket with the arm placed at the socket. The workflow is therefore calibrated in two different ways: metrically for localisation and grasping, and in image space for insertion.

### B. End-to-End Task Execution

For each cable in turn the following sequence is executed (Fig. 2, Algorithm 1).

**1) Initial configuration.** The arm moves to the home pose and the gripper is opened. Before the first cable, the operator has placed the connectors in the cradle with the board clamped.

**2) Identification and localisation.** The arm visits the scan poses and the system looks for the colour of the requested connector. If no cluster of that colour with plausible size is found above the table, the cable is declared absent, no grasp is attempted and the sequence proceeds to the next cable. The arm then takes three close views, and the connector position is taken as the mean over the views that see it.

**3) Grasp planning and execution.** A grasp is selected from the close views, the arm descends, the gripper closes and the connector is lifted. Success is judged by the finger position at closing and by a wrist-camera check after lifting (depth between the fingertips against the table depth in the lower image corners). In every logged grasp the finger-position check reported nothing (the closed gripper is almost fully shut on all three plugs), so the wrist-camera check is the effective confirmation.

**4) Transition to socket alignment.** The arm returns home and then moves to the post-grasp pose. No further check that the connector is still in the gripper is made before the servo starts. There the servo chooses the marker belonging to the grasped cable, measures the in-plane position of the connector between the fingertips, and shifts its entrance goal accordingly.

**5) Visual servoing and alignment.** In the pre-insertion stage the arm aligns the marker with a standoff reference. In the entrance stage it advances along the measured wall normal to the entrance reference, applying a sideways-first rule so that the connector is lined up before it moves toward the wall.

**6) Physical insertion.** In the final stage the arm advances to the taught seated depth at low speed. No force sensor is available; contact is inferred when the tool moves less than commanded, or when the marker plane shifts, which indicates that the board is yielding. The seated stage ends when the apparent marker size is within a tolerance of the taught size.

**7) Completion.** The gripper is opened partway, the arm backs straight out along the camera axis, and the gripper is then opened fully, so that the fingers do not strike neighbouring cables at the board. The arm returns home and the next cable is processed.

**Verification.** The only completion criterion implemented is image based: the apparent marker size at the end of the seated stage matches the taught size. This is a depth proxy. The system has no independent seating sensor, so a completed cycle is reported as "seated view reached", not as a verified insertion.

### C. Subsystem Coordination

**Transition conditions.** Grasping to servoing requires that the grasp stage ends without error, which includes grasps that neither the finger check nor the wrist camera confirmed (9 of 60 logged grasps). Servoing starts only after the post-grasp pose is reached. The seated stage starts only after the entrance reference is accepted, and release starts only after the seated stage ends, whatever its outcome. A cable counts as completed only if the seated view is reached.

**Treatment of grasp uncertainty.** The connector sits in the fingers differently on every grasp. The system measures the in-plane offset of the connector between the fingertips at the post-grasp pose (sideways for all three connectors, also vertical for USB-A) and shifts the entrance goal by it. The protrusion of the plug beyond the fingers is not compensated; the entrance and seated depths are the taught values. Contact detection is also what limits damage from a plug that sits further out than taught: the arm stops when it does not follow a command.

**Failure detection and recovery.** The failures that are detected and acted on are:

| Detected condition | Response |
|---|---|
| Colour of the requested cable not found on the table | Cable marked absent, no retry, next cable |
| Grasp not confirmed (fingers closed on nothing) | Gripper opened, arm homed, grasp retried once |
| Marker lost before the seated stage (plug still held) | Insertion retried once from home, plug kept |
| Arm motion fault, no motion path or timeout before release | Arm homed, operator removes the connector, gripper opened, servo attempted again (without a check that a connector is held) |
| Seated depth not reached after contact stop | Plug released by the servo; cable marked failed, not retried (the gripper is empty) |
| Distance to goal flat for 30 s | Servo stopped, treated as an insertion failure |
| Two cables in a row fail | Run stops (assumed systemic) |

The run stops when every requested cable is completed or absent, and is reported as complete only if at least one cable was completed. Operator intervention is required in two situations: removing a connector that remains in the gripper after a failed insertion, and recovery after a stopped arm.

**Operational assumptions.** The board is clamped (a board that yields is detected as contact and stops the servo); the connectors lie in the cradle; the three colours are distinguishable under the lighting; each socket has a taught entrance and seated reference; and one cable is grasped at a time.

### D. Integrated Experimental Results

All results come from the runs recorded in the integrated workflow between 1 and 6 December 2026. The workflow was modified between runs; the counts below are therefore attempt counts under a changing configuration, not a controlled benchmark. Each cycle was one cable, grasped and servoed once. We separate them into the final configuration (after the partial-release change) and all valid attempts.

**TABLE I. Integrated attempts, all valid logged attempts.**

| Cable | Grasps reported held | Insertion attempts | Seated view reached |
|---|---|---|---|
| Power | 26 / 27 | 15 | 9 |
| Aux | 15 / 19 | 12 | 9 |
| USB-A | 19 / 19 | 14 | 12 |
| **All** | **60 / 65** | **41** | **30** |

**TABLE II. Final configuration (from the partial-release version onward).** Most power grasps in this period were followed by hand-run servo tests that are not part of these counts.

| Cable | Grasps reported held | Cycles reaching an insertion attempt | Seated view on first attempt |
|---|---|---|---|
| Power | 13 / 13 | 6 | 4 / 6 |
| Aux | 5 / 5 | 4 | 3 / 4 |
| USB-A | 4 / 4 | 3 | 2 / 3 |
| **All** | **22 / 22** | **13** | **9 / 13** |

Complete runs with all three cables done took 390–534 s of active stage time (6.5–8.9 min) in four runs; a run of the same three cables at the final arm speeds, with one cable failed, took 329 s. Mean stage times were 64–71 s per grasp and 54–65 s per insertion before the speed increase (the 99 s of USB-A is from the first runs, with a slower arm).

**Failure modes observed.**
- *Grasp:* the fingers closed on nothing in 4 aux and 1 power grasps of the 65. In 9 further grasps (6 aux, 3 power) the plug was reported held although neither the finger check nor the wrist camera confirmed it. All 9 were counted as held in Tables I–II.
- *Transfer:* one cable (power) was lost between the grasp and the start of servoing. This was detected by a wrist-camera check at home that is not part of the final workflow.
- *Servo:* the seated depth was not reached in 6 power and 2 aux insertions; in the cases recorded in detail the servo had stopped on contact with the board moving 10–22 mm. The marker was lost once (aux); one run was stopped because no motion path to the target existed (USB-A); one early USB-A run stalled before reaching the seated stage and timed out after 481 s.
- *Wrong cable:* at least once (interrupted run, 15:33) the colour range of the requested cable accepted a plug of another connector when the requested one was absent, and the arm grasped it.
- *Interventions:* none of the figures counts the operator interventions needed after failed insertions.

**Subsystem versus complete-task performance.** Grasping reports 60/65 held in the integrated setting (92%), but in 9 of the 60 neither check confirmed it, and a reported grasp does not guarantee a successful insertion: the cable-level yield in the final configuration is 9/13. Servoing run by hand with the plug placed in the gripper (development runs of all dates, including teaching, aborted and early-version runs) ended at the seated view in 8 of 16 aux, 8 of 17 USB-A and 4 of 16 power runs; a further 5, 2 and 1 runs ended at the earlier "advanced to depth" criterion, and 2, 6 and 7 were stopped (aux, USB-A, power). These runs mix software versions and are not comparable with the integrated attempts.

**What these results do and do not show.** They show that the full cycle of localisation, grasp, transfer, servoing and release runs on the arm for each of the three connectors. They do not show insertion success, because there is no independent seating check; they do not provide success rates with confidence intervals, because the trial count per connector (3–6 in the final configuration) is small, the configuration changed between runs, and attempts were not independent (the same set-up and calibration, operator resets in between).

### E. System-Level Limitations

1. **No independent seating verification.** Completion is a vision-based depth proxy. The comparison with the real task (current flow, continuity, a switch) is missing.
2. **Taught image references.** The entrance and seated references are taught per socket with a particular grasp. A plug that protrudes further than taught is detected only through contact, not compensated.
3. **No force sensing.** Contact is inferred from motion not following the command and from board movement; the board must be clamped.
4. **Grasp confirmation.** The finger-position check confirmed none of the logged grasps; the wrist-camera check is the only confirmation, and it was marginal for the aux plug (6 of 19 aux grasps were unconfirmed).
5. **No verification before servoing.** Whether the connector is still held is not checked after the grasp stage. A lost plug, or a retry after the operator emptied the gripper, can therefore lead to a servo run with an empty gripper, which was observed to report the seated view reached.
6. **Colour discrimination.** Two of the three connector colours (green, blue) overlap in hue, and a colour match can select the wrong plug when the requested one is absent. No cable-identity check is made in the final workflow.
7. **Open-loop transfer.** The connector's pose in the gripper is measured once, at the post-grasp pose, and not tracked during the servo.
8. **Single camera.** The marker must stay visible; the plug can occlude it near the socket.

---

### Algorithm 1: End-to-end cable grasping and insertion

```
Input : requested cables C, in processing order
Output: status of each cable ∈ {completed, failed, absent}

home the arm; open the gripper
failures ← 0
for each c ∈ C, in order, while failures < 2:
    ── Perception and grasp (at most two grasps) ──
    for g = 1, 2:
        scan the workspace from the stored scan poses; merge colour-segmented depth
        if no cluster of colour(c) is found:  status[c] ← absent; next cable
        take three close views over the estimated position
        plan a grasp on the housing from the close views (antipodal, collision-free)
        execute the grasp: descend, close, lift
        if reported held: break
        open the gripper; home
    if not held: status[c] ← failed; next cable
    ── Transition and servoing (at most two attempts) ──
    for i = 1, 2:
        home; move to the post-grasp pose
        select the socket s of the grasped cable
        measure the in-plane position of the connector between the fingertips; shift the entrance goal
        servo the marker of s to the pre-insertion reference, then to the entrance reference
            (sideways-first; stop if the distance to goal stays flat)
        advance to the taught seated depth; stop on contact (non-following or marker-plane shift)
        if the servo stopped before the seated stage ended:
            home                                          # nothing was released
            if the marker was lost: continue              # plug still held, servo once more
            operator removes the connector; open the gripper; continue
        open the gripper partway; back out along the camera axis; open the gripper fully
        status[c] ← completed if the marker size is within tolerance of the taught size else failed
        break                                             # released: never retried
    if status[c] is not set: status[c] ← failed
    failures ← 0 if status[c] = completed, failures + 1 if failed (absent: unchanged)
return status
```

Note: a connector that has been released is never servoed again, because the gripper is empty and the plug is where the release left it.

---

### Fig. 1: Proposed system architecture (block diagram)

```mermaid
flowchart LR
  subgraph HW[Shared hardware and calibration]
    A[6-DoF arm + 2-finger gripper]
    B[Wrist RGB-D camera]
    C[Hand-eye transform, intrinsics, base frame]
    D[Board with socket markers, clamped]
    E[Cable cradle with 3 colour-coded connectors]
  end
  P[Perception and localisation<br/>colour segmentation, multi-view merge, close views] -->|cable identity, 3-D position| G[Grasp planning and execution<br/>search over jaw pose, closing, lift]
  G -->|grasped cable, held?| T[Transition<br/>hold verification, post-grasp pose]
  T -->|socket selection, plug offset in gripper| V[Visual servoing and insertion<br/>pre-insertion, entrance, seated, release]
  V -->|outcome| S[Task sequencer<br/>stage transitions, retries, termination]
  S --> P
  P --- B
  G --- A
  V --- B
  V --- D
  P --- E
  C -.-> P
  C -.-> G
  C -.-> V
```

### Fig. 2: Proposed task execution flowchart

```mermaid
flowchart TD
  Start([Start]) --> Home[Home arm, open gripper]
  Home --> Next{Cable left to process?}
  Next -- no --> End([Report completed / failed / absent])
  Next -- yes --> Scan[Scan, locate cable by colour]
  Scan --> Found{Colour found?}
  Found -- no --> Absent[Mark absent, no retry] --> Next
  Found -- yes --> Grasp[Close views, plan, execute grasp, lift]
  Grasp --> Held{Reported held?}
  Held -- no --> Retry1{Second grasp left?}
  Retry1 -- yes --> Scan
  Retry1 -- no --> Fail1[Mark failed] --> Next
  Held -- yes --> Post[Home, post-grasp pose, select socket, measure plug offset]
  Post --> Servo[Servo: pre-insertion, entrance, seated]
  Servo --> Stop{Stopped before the seated stage ended?}
  Stop -- yes --> Retry2{Second attempt left?}
  Retry2 -- yes, marker lost --> Post
  Retry2 -- yes, motion fault: operator empties gripper --> Post
  Retry2 -- no --> Fail1
  Stop -- no --> Rel[Open partway, back out, open fully]
  Rel --> Seat{Marker size at seated depth?}
  Seat -- yes --> Done[Mark completed] --> Next
  Seat -- no --> Fail1
```

---

## 9. Missing information requiring clarification

1. **Seating verification.** No independent measurement of insertion exists. If a check is available (continuity, current, a switch, a visual inspection protocol), define it and score past runs against it. Without it Tables I–II must be labelled "seated view reached".
2. **Human observations.** Some insertions were observed by eye (e.g. a USB-A plug confirmed inserted during the freeze) but are not recorded. If those observations are to be used, they need to be logged per trial.
3. **Trial definition and count.** Decide what counts as a trial, how many trials per connector are reported, and which runs belong to the reported configuration. At present the final configuration has 3–6 cycles per connector; the speed settings in the final configuration apply to one complete run.
4. **Exclusions.** Two attempts that ran with an empty gripper (a retry after release in the version of 17:33), one cable blocked by a cable-identity check later removed, and runs stopped by the operator are excluded or flagged; confirm this choice.
5. **Operator interventions.** Hand-overs and resets are not logged as a count per run.
6. **Board clamping state.** Several contact stops moved the board by 10–22 mm; it is not recorded in each run whether the board was fully clamped.
7. **Grasp-level ground truth.** The 9 grasps that neither check confirmed were counted as held; whether the plug was actually held is known only from the later servo.
8. **Calibration accuracy.** Hand-eye calibration residuals and the localisation error (mm) of the sticker-based position against ground truth are not available in the integrated data.
9. **Random versus fixed order.** Early integrated runs used a random cable order, later ones a fixed order (power, aux, USB-A). Confirm which order should be described in the paper.
10. **Standalone subsystem baselines.** Controlled grasp-only and servo-only trials with a stated protocol (n, start state) are not available; only development runs exist.
11. **Cycle-time definition.** The reported times are the sum of recorded stage durations; wall-clock time including operator pauses is not recorded.
12. **Light and cradle placement variation.** The test conditions (illumination, repeatability of the cradle position, which plug is present) are not recorded per run.
13. **Check before servoing.** A wrist-camera check that a connector is held existed in the integrated workflow and is switched off in the final configuration (it reported "nothing" for a thin aux plug that the camera frames show between the fingertips). Decide whether the paper reports it as absent, or whether it is re-enabled with a threshold suited to the aux plug and the runs repeated.
14. **Retry after an operator hand-over.** After a motion fault before release, the operator empties the gripper and the servo is attempted again with nothing in the gripper. Decide whether this behaviour is described as is, or changed to a new grasp before the paper's final runs.
