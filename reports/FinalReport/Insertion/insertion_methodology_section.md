# Insertion Methodology Section (paper draft)

Everything in this file is meant to go into the paper. File names, code names and internal identifiers are kept out on purpose. Figure assets, missing information and the evidence mapping are in `insertion_internal_notes_and_verification.md`, which is for internal review only.

The draft describes only the active method: translation-only visual servoing on a printed marker, three taught reference views, and image-based seating criteria. It states what was and was not measured. In particular no independent seating sensor was used, so no result below is a verified insertion.

---

## III. Visual-Servoing Insertion

### III-A. Problem Formulation

After a connector has been grasped by its rigid housing, it must be brought to its socket on a fixed board and pushed in along the socket axis. The socket axis is taken to be normal to the board. Three cable connectors are considered: an audio (aux) plug, a USB-A plug and an IEC power plug. They are inserted into three sockets on the same board.

A full insertion needs the plug axis to be aligned with the socket axis in two lateral directions, in tilt and in roll, and then needs a controlled travel along the axis. This method controls three translations only. The tool orientation is held at the value it has when the servo starts. That value comes from a post-grasp pose that was levelled once against the board, so that the optical axis is within 0.5° of the wall normal. Tilt and roll of the plug relative to the socket are neither measured nor corrected.

The difficulties addressed are:

1. **Grasp uncertainty.** The plug sits differently in the gripper at every grasp. Over 31 depth-camera captures the plug tip varied by 17 to 22 mm in extension out of the gripper (standard deviation about 6 mm), by 3 to 8 mm vertically and by 2 to 8 mm laterally. A camera-only goal fixed to the marker cannot see this.
2. **Calibration error.** The camera-to-tool transform has a held-out reconstruction error of about 5 mm (marker) to 8 mm (board).
3. **Tight tolerances.** The final lateral clearance is a few millimetres at most.
4. **No force sensing.** The arm has no force or torque sensor, so contact has to be inferred from how the arm moves.
5. **Marker visibility.** The plug and the board can occlude the marker close to the socket.

Operating assumptions:

- The board is rigidly clamped.
- The marker is planar and roughly fronto-parallel to the camera.
- The plug is held rigidly in the fingers.
- A person supervises with an emergency stop within reach.
- Reference views are taught beforehand by demonstration, and the insertion depth is one of them.

### III-B. Experimental Setup and Coordinate Frames

**Robot.** A Kinova Gen3 Lite (6 degrees of freedom, two-finger parallel gripper) is controlled through joint trajectories. Straight Cartesian tool paths are planned by a motion-planning service and converted to joint waypoints.

**Camera.** An Intel RealSense D405 is mounted on the wrist (eye-in-hand). The colour stream (848 × 480 px, mean focal length f ≈ 435 px) is used for servoing. Aligned depth is used only once per run, to locate the plug tip at the start (III-E).

**Board and markers.** Each socket has a printed planar ArUco marker (4 × 4 dictionary, side L = 30 mm) next to it on the board: IDs 11 (aux), 12 (USB-A) and 10 (power). The marker is a visual proxy for the socket. The socket-to-marker offset is not modelled; it is absorbed into taught reference views (III-E).

**Frames.**

- B: robot base.
- E: tool (gripper) frame.
- C: camera frame, x right, y down, z along the optical axis toward the board.
- M: marker frame.

R_BE is the tool rotation from forward kinematics. R_EC is the rotation part of the hand-eye transform.

Figure 1 shows the setup. Figure 2 shows the frames.

### III-C. Perception and Feature Extraction

A marker is detected in each colour frame. Its four corners u_i = (u_i, v_i), i = 1..4, give two image features:

$$
\mathbf{u}_c=\frac14\sum_{i=1}^{4}\mathbf{u}_i,\qquad
s=\frac14\sum_{i=1}^{4}\lVert \mathbf{u}_{i+1}-\mathbf{u}_i\rVert \quad(\text{indices mod }4)
$$

where u_c is the marker centre (px) and s is its mean side length (px). The feature vector is ξ = (u_c, s). The marker's in-plane rotation and its perspective distortion are not used.

For a fronto-parallel marker the pinhole model gives the marker distance:

$$
\hat Z=\frac{fL}{s}
$$

and the camera-frame position of the marker centre:

$$
\mathbf P(\xi)=\hat Z\begin{bmatrix}(u_x-c_x)/f\\(u_y-c_y)/f\\1\end{bmatrix}
$$

where (c_x, c_y) is the principal point. Marker distance is therefore estimated from apparent size and not from the depth image. Size is a coarse depth cue. At a distance of 130 mm, one pixel of side length corresponds to about 1.3 mm of distance.

**Perception failure handling.** If the marker is not detected in more than six consecutive frames, the run is aborted. The one exception is the final stage, described in III-G.

### III-D. Visual Servoing Law

**Desired features.** Each stage has a desired feature vector ξ* = (u*, s*), taught as an image of the marker at a desired pose (III-E). Its desired position is P* = P(ξ*).

**Error.** The camera displacement that would bring the marker to its desired image position and size is:

$$
\mathbf e=\mathbf P(\xi)-\mathbf P(\xi^{*})\in\mathbb R^{3}\ \text{(camera frame, m)}
$$

Moving the camera by e changes the marker's camera-frame position from P(ξ) to P(ξ*). This holds because a pure camera translation moves the marker point rigidly in C.

**Relation to standard IBVS.** For a point feature (x, y) = (X/Z, Y/Z) with depth Z, and a camera translation v, the classical interaction matrix for the feature vector (x, y, Z) is:

$$
\begin{bmatrix}\dot x\\\dot y\\\dot Z\end{bmatrix}=
\begin{bmatrix}-1/Z&0&x/Z\\0&-1/Z&y/Z\\0&0&-1\end{bmatrix}\mathbf v
$$

and classical IBVS commands v = −λ L⁺ (ξ − ξ*). Because this map from P to ξ is invertible, the required displacement can be written down exactly. The method inverts the model in closed form, which is a full, non-linearised step with unit gain. The interaction matrix is never formed. Convergence speed is set by the motion profile (III-F), not by a gain λ. Depth comes from marker size, not from a depth sensor. By the classification used in this paper, the method is image-feature-based with scale-derived depth.

**Translation only.** The tool orientation is held at the rotation R_h that it has when the servo starts. With R_BE = R_h constant, the camera and the tool translate together, and the commanded displacement in the base frame is:

$$
\Delta\mathbf p_B=\mathbf R_h\mathbf R_{EC}\,\tilde{\mathbf e}
$$

Only the rotation part of the hand-eye transform enters. Its translation part, which is the camera offset from the tool, drops out because the orientation never changes. Residual error in the hand-eye rotation changes the direction of each step, and the closed loop corrects it on the next observation.

**Sideways-first rule (entrance stage).** Let e_xy be the lateral components of e. If ‖e_xy‖ > δ_a = 2.5 mm and fewer than five consecutive such corrections have been made, the commanded error is lateral only:

$$
\tilde{\mathbf e}=[e_x,\;e_y,\;0]^{\top}
$$

Otherwise ẽ = e. The counter is reset once ‖e_xy‖ ≤ δ_a. This lines the plug up before it moves toward the board. After five tries the approach goes on even if the lateral error is still above δ_a.

**Speed limits.** The tool speed for a piece with length ‖ẽ‖ is:

$$
v=\min\!\big(v_{\max},\ \max(v_{\min},\,2\lVert\tilde{\mathbf e}\rVert)\big)
$$

with v_min = 10 mm/s. The upper limit v_max depends on the stage:

| Stage | v_max |
| --- | --- |
| Pre-insertion | 80 mm/s |
| Entrance, marker side s < 60 px (far from the board) | 80 mm/s |
| Entrance, marker side s ≥ 60 px (about the last 80 mm before the board) | 15 mm/s |
| Seated | 15 mm/s |

Contact-phase speeds are capped at 30 mm/s.

### III-E. Reference Views and Grasp Compensation

**Three taught views per socket.** Each socket has three taught views of its marker, each given by a centre and a size (px):

1. **Pre-insertion.** A stand-off view, about 300 mm from the board.
2. **Entrance.** The plug at the socket mouth.
3. **Seated.** The plug fully inserted.

Pre-insertion and entrance views are taught by placing the arm by hand and recording the median marker features over about one second. The seated view is taught with a person in the loop. From the entrance, the operator steers the plug in with commands of at most 3 mm each and says when the plug looks seated. The marker features at that moment are stored. Insertion depth is therefore taught and not computed from connector geometry. It is a human judgement of seating.

An additional constant offset in image space (a few tens of pixels) is applied to the aux entrance goal. It was tuned by hand during experiments.

**Lateral grasp compensation.** The plug's lateral position between the fingertips is estimated once at the start from the midpoint of the two fingertips in the image (median over 15 frames). The goal centres move by the difference between this value and the one at teaching time. A shift above 25 px is rejected as a detection error. This estimate is used for aux and power.

**Tip-based compensation (USB).** For USB, a taught plug-tip position T₀ = (x₀, y₀) exists. At the start, the tip position T = (x, y, z) of the plug in the camera frame is measured from the median of six aligned depth frames. The tip is the topmost part of the closest blob that reaches the lower part of the frame. Measurements outside a plausibility window are rejected. The goals are then moved so that the tip ends at the same place relative to the marker:

$$
\Delta u=\frac{f\,\Delta x}{Z^{*}},\qquad
\Delta v=\frac{f\,\Delta y}{Z^{*}},\qquad
s'=\frac{fL}{Z^{*}+\Delta z}
$$

with Δ = T − T₀ and Z* = fL/s*. This is a first-order correction. For USB the extension (out-of-gripper) component Δz is set to zero, because including it moved the seated goal about 12 mm short of the taught depth in experiments (see III-K).

### III-F. Motion Generation

Every commanded translation is executed as a straight Cartesian line of the tool. It is planned by the motion-planning service with waypoints at most 5 mm apart, converted to joint waypoints, and fitted by cubic polynomials in the path fraction σ ∈ [0, 1].

**Time law.** The motion along the path is a quintic polynomial in time:

$$
\sigma(t)=\dot\sigma_0\,t+c_3t^3+c_4t^4+c_5t^5,\qquad t\in[0,T]
$$

with boundary conditions σ(0) = 0, σ̇(0) = σ̇₀, σ̈(0) = 0, σ(T) = 1, σ̇(T) = σ̇_T and σ̈(T) = 0. The coefficients solve:

$$
\begin{bmatrix}T^3&T^4&T^5\\3T^2&4T^3&5T^4\\6T&12T^2&20T^3\end{bmatrix}
\begin{bmatrix}c_3\\c_4\\c_5\end{bmatrix}=
\begin{bmatrix}1-\dot\sigma_0T\\\dot\sigma_T-\dot\sigma_0\\0\end{bmatrix}
$$

The initial rate σ̇₀ is the measured joint velocity projected onto the path tangent. A replacement trajectory therefore starts at the speed the arm already has, which gives continuous position, velocity and acceleration at each splice.

The end rate is σ̇_T = 0 for a final move, which ends at rest. For a cruise piece it is σ̇_T = v/L_p, where L_p is the piece length. The duration T is the value closest to a nominal one that keeps σ̇ ≥ 0 and σ ≤ 1.02 on the interval. The nominal values are T = max(0.6, 1.875 L_p/v) for a final move and T = max(0.3, 2L_p/(σ̇₀L_p + v)) for a cruise piece. The factor 1.875 is the peak speed of a rest-to-rest quintic.

**Closed loop.** At every camera frame (about 12 observations per second in the recorded runs) the marker is detected and e computed, and a measurement is recorded. A new trajectory is sent only once half the duration of the previous one has elapsed. Replacing the trajectory on every frame was found to stall the arm.

- **Cruise.** The piece has length h = min(vH, ‖ẽ‖ − d_f) along ẽ, with H = 1.2 s. It ends at cruise speed.
- **Final move.** If ‖e‖ ≤ d_f = 15 mm, or if a cruise piece would be shorter than 10 mm, the whole remaining ẽ is covered by one final move that ends at rest. Its peak speed equals the stage speed limit.
- **Waypoint stages.** For the entrance stage (when a seated view exists) d_f = 0: it never ends at rest.

### III-G. Insertion Execution and Contact Handling

**Stage sequence.** Starting from the post-grasp pose with the plug held:

1. **Pre-insertion.** Servo to the pre-insertion view. Done when the marker centre is within τ_u = 9 px of the goal in each image axis and its size within τ_s = 4 px. The arm stops and pauses for 1 s.
2. **Entrance (waypoint).** Servo to the entrance view with the sideways-first rule. The stage ends without stopping once ‖e‖ ≤ 15 mm and ‖e_xy‖ ≤ 8 mm (or the pixel tolerance of stage 1 is met). The seated stage then starts at the speed the arm has. A contact stop within 15 mm of the entrance goal is also treated as arrival.
3. **Seated.** The goal size is the taught seated size s*_s. The goal centre is replaced by the marker centre at the first valid frame of this stage. Only depth is servoed:

$$
\mathbf e=\mathbf P(\mathbf u_0,\hat Z)-\mathbf P(\mathbf u_0,\hat Z^{*}_s),\qquad \hat Z^{*}_s=\frac{fL}{s^{*}_s}
$$

The camera therefore moves along the line of sight to the marker point, which keeps the marker's image position. A plug that is already in the socket cannot be re-centred, so lateral error is held and not corrected. The stage is done when |s − s*_s| ≤ 1 px. If the marker disappears in the last frames at a size within 4 px of s*_s, the stage counts as arrived. The stage is abandoned after six consecutive small corrections that never arrive.

**Contact detection without force sensing.** Two tests run on the commanded and measured tool motion.

1. **Following test.** Let a(t) be the arc length the plan says should be covered by time t. Let m be the tool displacement since the piece was sent. If a(t − 0.2 s) > 4 mm and m < κ a(t − 0.2 s), the arm is blocked. κ = 0.3 for cruise pieces and κ = 0.5 for final moves. This test runs in every stage.
2. **Stall test.** During a final move, the measured tool speed v_m over a sliding window w is compared with the planned speed v_p. If v_p > 2 mm/s and v_m < 0.25 v_p for a hold time h_s, the arm is stalled. The test starts 0.5 s after the move. The window and hold time shrink with the planned peak speed so that the command overruns the contact by about 3 mm: the total detection time is clipped to [0.16, 0.65] s, with w ≤ 0.25 s and h_s ≤ 0.4 s.

Neither test can tell seating from a jam or a plug resting on the rim. When one fires, the arm stops and holds. In the seated stage this ends the stage like an arrival. Elsewhere it aborts the run.

No lateral search or other corrective motion after a stop is performed in this configuration.

**Termination and verdict.** After the seated stage ends, the marker is measured again (median of 10 frames). The seated view is reported as reached when

$$
|s-s^{*}_s|\le 2.5\ \text{px}
$$

(about 3 mm of distance). If the marker cannot be seen, the verdict is "not reached". The lateral error of the marker relative to the taught seated centre is reported but is not part of the verdict, because it depends on how the plug sits in the grasp.

**Release and retreat.** The gripper is partially opened first, so that the fingers do not knock the neighbouring cables. The tool then moves straight back 150 mm along the camera axis, at up to 80 mm/s. If no straight path exists, it tries 100, 60 and 30 mm. The gripper is then opened fully. Retreat is done only if the release succeeded, because backing off while still gripping would pull the plug out. If a run is aborted after reaching the entrance stage, the arm retreats the same way without release.

**Task-level recovery.** A supervisory executive runs the servo from the home pose and allows at most two insertion attempts per cable. It stops a run if the distance to the goal stays flat (less than 1 mm of change) for 30 s, or after 600 s. It does not retry once the servo has released the plug, because the plug is no longer in the gripper. In the 25 attempts reported in III-J, no second attempt was needed or made.

### III-H. Algorithm

```latex
\begin{algorithm}[t]
\caption{Marker-based translation servoing and insertion}
\begin{algorithmic}[1]
\REQUIRE Taught goals $\xi^*_{\mathrm{pre}},\xi^*_{\mathrm{ent}},\xi^*_{\mathrm{seat}}$; marker side $L$; held rotation $\mathbf R_h$
\STATE Measure plug offset (fingertips or tip depth); shift $\xi^*_{\mathrm{ent}},\xi^*_{\mathrm{seat}}$ (III-E)
\FOR{stage $\in\{\mathrm{pre},\mathrm{ent},\mathrm{seat}\}$}
  \LOOP
    \STATE Detect marker; \textbf{if} lost for more than 6 frames \textbf{abort}
    \STATE $\mathbf e\leftarrow\mathbf P(\xi)-\mathbf P(\xi^*)$
    \IF{stage reached (tolerances of III-G)}
      \STATE \textbf{break}
    \ENDIF
    \STATE Apply sideways-first rule (entrance) $\rightarrow\tilde{\mathbf e}$
    \IF{blocked (following test)}
      \STATE stop; \textbf{if} entrance and $\lVert\mathbf e\rVert\le 15$ mm \textbf{break} \textbf{else abort}
    \ENDIF
    \IF{send time reached}
      \STATE Choose cruise piece or final move; send quintic line; $\Delta\mathbf p_B=\mathbf R_h\mathbf R_{EC}\tilde{\mathbf e}$
      \IF{final move} \STATE wait while checking the stall test \ENDIF
    \ENDIF
  \ENDLOOP
\ENDFOR
\STATE Measure marker; verdict $|s-s^*_{\mathrm{seat}}|\le 2.5$ px
\STATE Partially open gripper; retreat 150 mm along camera axis; open fully
\end{algorithmic}
\end{algorithm}
```

### III-I. Proposed Figures

Fig. 1 and Fig. 2 are diagrams to be drawn. The other figures can be made from recorded runs (asset mapping is in the internal notes).

- **Fig. 1. Experimental setup.** Kinova Gen3 Lite with a wrist-mounted RealSense D405 holding a plug in front of the socket board. The three sockets with their ArUco markers are labelled.
- **Fig. 2. Coordinate frames.** Base frame B, tool frame E, camera frame C (x right, y down, z toward the board) and marker frame M. The hand-eye transform is shown between E and C.
- **Fig. 3. Image features and error.** Current marker (green) and desired marker (red) in the wrist-camera image, with the centre offset and the size difference labelled. The corresponding camera-frame error e is drawn next to it.
- **Fig. 4. Control architecture.** Block diagram: camera, marker detection, features (u_c, s), depth from size, error e, sideways-first rule and speed schedule, straight-line planning with quintic time law, joint trajectory controller, arm, and back to the camera. The contact tests are shown as a side path that stops the arm.
- **Fig. 5. Taught reference views.** Pre-insertion, entrance and seated images of one marker with the goal square drawn.
- **Fig. 6. Alignment and insertion sequence.** Frames from one run at the start of pre-insertion, the end of pre-insertion, the entrance, the seated view and after retreat.
- **Fig. 7. Marker size against time** with the three goal sizes and stage changes marked. It shows approach and convergence.
- **Fig. 8. Image path of the marker centre** from start to the goals.
- **Fig. 9. Camera-frame offset components against time**, one plot per stage change.
- **Fig. 10. Final depth error** (marker size minus taught seated size) for every attempt, by cable, with failures marked.

### III-J. Experimental Evaluation

**Data.** All results are from the real arm, on 6 December 2026, under the final configuration. The configuration is the one described above, with an 8 mm waypoint tolerance, the board-motion check switched off, a 40 px aux entrance offset and the USB goal corrected for the tip's lateral and vertical position only. Earlier runs with other parameter values or software versions are excluded. All attempts were started by the task executive after a grasp. The result is **25 insertion attempts**: aux 8, USB 7, power 10. The parameter set was tuned on the same day on the same board, so these numbers describe the final configuration after tuning and are not held-out trials.

**Success criterion.** "Reached" means the seated criterion of III-G: marker size within 2.5 px of the taught seated size after the final stage. **No independent seating sensor was used, so this is not a verified insertion.** It is a statement about camera depth relative to a taught view.

| Cable | Attempts | Seated view reached | Rate | 95% Wilson interval |
| --- | --- | --- | --- | --- |
| Aux | 8 | 7 | 87.5% | 52.9–97.8% |
| USB-A | 7 | 6 | 85.7% | 48.7–97.4% |
| Power | 10 | 8 | 80.0% | 49.0–94.3% |
| All | 25 | 21 | 84.0% | 65.3–93.6% |

**Failures (4):**

- One aux attempt: the marker disappeared at 103.3 px (goal 104.0 px), so the servo counted the stage as arrived, but the final measurement found no marker and the verdict is "not reached".
- Two power attempts: the seated stage gave up after six small corrections without arriving, with the marker 3.0 and 4.5 px smaller than at the seated view (about 4 and 6 mm short in depth).
- One USB attempt: no straight Cartesian path from home. This is a motion-planning failure before servoing started.

**Retries.** There were no retries: all 25 attempts are first attempts, and no second attempt was made.

**Convergence** (mean over attempts that reached the seated view):

| Quantity | Aux (n = 7) | USB-A (n = 6) | Power (n = 8) |
| --- | --- | --- | --- |
| End of pre-insertion: centre error (px, u / v) | 2.2 / 0.8 | 3.4 / 0.8 | 2.6 / 1.0 |
| End of pre-insertion: size error (px) | 0.4 | 0.1 | 0.3 |
| Entrance handover: remaining distance (mm) | 10.7 | 12.1 | 12.6 |
| End of seated stage: size error (px) | 0.50 | 0.77 | 0.56 |
| End of seated stage: depth error (mm) | 0.6 | 1.0 | 0.8 |
| Centre error against the taught seated centre (mm, horizontal / vertical) | 5.3 / 2.7 | 0.9 / 0.7 | 2.0 / 8.0 |
| Time at end of pre-insertion (s) | 2.0 | 4.2 | 2.5 |
| Time at end of entrance (s) | 17.5 | 19.2 | 13.9 |
| Time at end of seated stage (s) | 19.7 | 23.9 | 18.3 |
| Recorded run duration with release and retreat (s) | 24.6 ± 3.9 | 29.2 ± 3.8 | 24.0 ± 3.6 |

Times are measured from the first recorded observation. The "entrance handover" distance is the remaining error at the moment control passes to the seated stage. The arm is still moving at that point, so it is not a final accuracy. Pixel errors are converted to millimetres with the marker distance at the seated view. Pooled over the 21 successful attempts, the run duration is 25.7 ± 4.2 s.

**Observations.**

- The size (depth) error at the end of the seated stage is within about one pixel.
- The lateral error relative to the taught seated centre is not small for aux (up to 6.4 mm horizontally) and power (up to 11.3 mm vertically). The criterion does not judge it. It reflects how the plug sits in the fingers and is not necessarily a socket misalignment. The method has no means to tell the two apart, because the plug-to-socket relation is not observed.

### III-K. Limitations and Observed Failure Modes

1. **No independent seating verification.** Success is defined by marker size. An earlier USB configuration reported "reached" while the plug was visibly not seated (see below).
2. **Translation-only.** Plug tilt and roll are not measured or corrected, and wall-normal tilt is calibrated once.
3. **Depth is a coarse cue.** One pixel of marker size is 1.3 to 1.4 mm of distance near the board. The marker plane is assumed fronto-parallel.
4. **Grasp sensitivity.** Plug extension from the gripper changes the depth at which the plug meets the socket. Applying the tip-based depth correction to USB shifted the seated goal about 12 mm short and produced reports of "reached" for a plug that was not seated. The out-of-gripper component was removed for that reason. The lateral fingertip estimate for aux and power sometimes found no fingertips and was then not applied.
5. **Taught references.** The method depends on taught views and on the person's judgement of seating. The entrance offset for aux was hand-tuned.
6. **Contact tests are ambiguous.** Seating, a jam and a plug on the rim look the same in tool motion.
7. **Hand-eye error.** About 5 to 8 mm in reconstruction. The closed loop absorbs it in free space but it limits how accurately lateral alignment can be judged.
8. **Supervision.** A person with an emergency stop was present. The board was clamped. A loose board changes the depth cue and the contact tests. The check for board motion is switched off.
9. **Statistics.** 25 attempts, one day, after same-day tuning, one board, three cables. No confidence is claimed beyond the intervals shown.
