# Grasping Methodology

*Paper-ready section. Numbers come from the recorded experiments of 1–6 December 2026; the source of every claim is listed in the separate internal verification appendix, which is not part of the paper. Equations use LaTeX. Text after the line "AUTHOR NOTES" is not paper text.*

---

## 1. Problem Formulation

### 1.1 Objective

The grasping stage acquires one of three cable connectors (USB-A, a 6.35 mm audio jack, and a power connector) from a fixture on a table with a two-finger parallel gripper and lifts it into a pose from which a vision-guided insertion stage can start. The connector to be grasped is named by the task controller; its position in the fixture is not given. The three cables lie in the fixture in any order, and the order changes between trials.

The stage must (i) find the named connector, (ii) estimate where to place the two finger pads, (iii) move the gripper there along a collision-free vertical approach, and (iv) close, lift, and report what it measured about the grasp.

### 1.2 Technical Challenges

1. **Small, thin parts.** The connector bodies are 6–36 mm across, while each finger pad is 6.0 mm wide. A lateral error of a few millimeters moves a pad off the body.
2. **Unknown pose.** The slot of each cable is random, so no position can be stored in advance.
3. **Poor depth on the parts.** Glossy and dark surfaces produce holes and edge artifacts in the depth image.
4. **Calibration error in the camera pose.** The camera is carried by the arm, so its pose is the product of forward kinematics and a hand–eye transform. Measured disagreement between views of the same connector is 15–21 mm (Section 5), much larger than the grasp tolerance.
5. **Neighboring colors.** The green and blue connectors differ by only about ten hue units, and the white fixture panel carries a bluish tint under the camera's automatic white balance.
6. **Weak grasp verification.** The gripper has no force sensor, and a thin connector barely changes the finger position when it is gripped.
7. **Reach.** A vertical grasp with the jaws turned across a connector may require a large wrist rotation near a joint limit.

### 1.3 Inputs, Outputs, Assumptions, Constraints

**Inputs.** The identity $c\in\{\text{USB-A},\text{audio},\text{power}\}$ of the connector to grasp; aligned color and depth images; the joint angles of the arm at each frame.

**Outputs.** An executed grasp (pre-grasp pose, vertical descent, closure, vertical lift); the estimated connector position; and two hold cues recorded after the lift.

**Assumptions.**
- Each connector type is identified by a color: a marker region of its own color (green for USB-A, pink for audio, blue for power).
- The fixture lies inside a known rectangular search region of the table, and the table height in the base frame is known.
- The nominal height of the fixture's top surface in the base frame is known to within a few millimeters.
- The jaw direction for each connector type is fixed in the base frame (Section 3.7), because the fixture orientation is constant.
- The approach is vertical, and the neighboring connectors are not modelled as obstacles.

**Constraints.** Joint position limits (with a 3° margin), peak joint speed, a straight-line approach, and the absence of force sensing.

---

## 2. Experimental Setup

### 2.1 Manipulator and Gripper

A Kinova Gen3 Lite (6 degrees of freedom) carries a two-finger parallel gripper. The finger pads were measured with the wrist camera by sweeping the gripper over several openings: each pad is 6.0 mm wide, 7.7 mm thick, and 25.1 mm long above the fingertip. The commanded opening is mapped to a jaw gap through a table measured in the same sweep. The tool center point (TCP) is at the fingertips, 35 mm along the tool axis from the tool frame; the offset was measured by touching a sheet of paper (0.032 m from a plane fit and 0.037 m from a tag, giving 0.035 m).

Joint moves use a quintic time law with an average speed of 25°/s for the largest joint and a peak of at most 60°/s. Straight-line moves run at 0.05 m/s average.

### 2.2 Sensing

An Intel RealSense D405 is mounted on the wrist (eye-in-hand) and delivers color and depth aligned to the color image at 848 × 480 pixels and 30 FPS. Automatic white balance and exposure are on. To reduce depth noise, several consecutive depth frames are combined by a per-pixel median: three frames per scan view and five per close view.

### 2.3 Connector Fixture and Workspace

The connectors stand in a fixed fixture of 3-D printed parts with a white top face of 150 × 51 mm, holding three connectors in a row at a pitch of about 50 mm (Fig. 1). The long axis of the fixture points at about 93° from the base $x$-axis (measured values 91–95°). Its top surface lies about 12–15 mm below the base-frame origin plane, and the wooden table lies at −41 mm. The search region for the connectors is the rectangle $x\in[205,295]$ mm, $y\in[-75,115]$ mm in the base frame. Each cable keeps its own routing, and the order of the three cables in the fixture is changed between trials.

### 2.4 Coordinate Frames and Calibration

Four frames are used (Fig. 2): the robot base $\{B\}$, the tool $\{T\}$, the camera optical frame $\{C\}$ (x right, y down, z forward), and the grasp frame $\{G\}$ at the TCP. The camera pose in the base frame at each frame capture is

$$\mathbf T_{BC}=\mathbf T_{BT}\,\mathbf T_{TC},\tag{1}$$

where $\mathbf T_{BT}$ is the tool pose from the arm's forward kinematics at the image time stamp, and $\mathbf T_{TC}$ is the hand–eye transform.

**Hand–eye transform.** $\mathbf T_{TC}$ was obtained in an earlier calibration with a fixed tag: the arm visited about 15 poses around the tag and the transform was solved from $\mathbf T_{BT,i}\,\mathbf T_{TC}\,\mathbf T_{CA,i}=\text{const}$ with a standard hand–eye solver. Its values are a translation of $(-8.0,\,-49.6,\,-91.0)$ mm and a rotation of 1.9°. Re-checked on 19 November 2026 with a marker and a chessboard: the held-out error of the stored transform was 4.9 mm (marker, maximum 8.9 mm) and 8.3 mm (chessboard, maximum 12.6 mm). A new estimate improved the marker error only from 4.9 to 4.1 mm, and the transform in use was kept.

**Intrinsics.** The factory intrinsics $\mathbf K$ of the camera are used. The held-out reprojection error of a chessboard check was 0.245 px.

**Consistency of the calibration.** A preliminary scan analysis (14 views, 7 November 2026) fitted the table plane in each view: the tilt of the fitted plane ranged from 1.4° to 6.5°, and the fitted table height varied with a standard deviation of 4.9 mm (range 17.8 mm). On the seven-pose scan used later, the same sticker appeared 19 mm apart across the views when the clouds were stacked with the kinematics only, and 25 mm apart after a trimmed iterative closest point (ICP) alignment; ICP is therefore not used, because a flat table observes only height and tilt.

**Other fixed values.** The table height ($z=-41$ mm), the fixture orientation, and the nominal height of the fixture top ($z=-12$ mm) were measured from the real setup in earlier sessions.

---

## 3. Grasping Methodology

### 3.1 Overview

The method (Fig. 3) works in two stages. A coarse stage localizes the named connector from a point cloud of the whole search region by its color. A fine stage then re-observes the connector from three close views, estimates its center from the colored region in each view, averages the three estimates, fits a grasp from the colored pixels, and executes a vertical grasp. All geometry of the grasp comes from the connector's colored region and the depth image; no connector model is used.

### 3.2 Workspace Scan and Point Cloud

The arm starts from a fixed home pose with the gripper open. It then visits seven camera poses recorded in advance by hand, with the camera 0.20–0.29 m from the workspace and its optical axis tilted 30°–71° from the vertical. One of the seven falls outside the joint-limit margin and is skipped, so six views are captured. Each view is the median of three depth frames. The depth image is back-projected to 3-D with Eq. (2) and cleaned with three filters: removal of pixels where the depth jumps (flying pixels), averaging of points inside voxels of 0.8 mm, and removal of isolated points (Eq. 3). The six clouds are stacked in the base frame using the kinematics only.

In parallel, the pixels of the connector's color (Section 3.3) are back-projected to a second cloud with finer filters (0.5 mm voxels).

### 3.3 Color-Based Connector Detection

**Color mask.** Each image is converted to HSV and a pixel belongs to the color of connector $c$ if its hue, saturation, and value lie inside the ranges of $c$ (Eq. 4). The mask is opened with a 3 × 3 element to remove isolated pixels. The ranges were set from measurements of the three connectors under the lab lighting (hue 72–97 for green, 147–178 for pink, 100–125 for blue; minimum saturation 80, 35, and 150).

**Blob-level color decision.** Green and blue are adjacent in hue: about 5% of the pixels of the blue connector (its shaded, saturated edges) fall inside the green range (Fig. 4b). A per-pixel rule would therefore mistake the blue connector for green when no green connector is present. The method groups all green-or-blue pixels into connected blobs first and decides the color of each blob once, from the median hue of its pixels (Eq. 5): a blob is green if the median is at most 97, blue if it is at least 100, and rejected in between. Small blobs (under 60 px for green, 100 px for blue) are discarded.

### 3.4 Coarse Localization

The table plane is fitted by RANSAC to the points within 30 mm of the known table height (Eq. 6). Colored points between 3 mm and 80 mm above the plane and inside the search region are clustered by density (Eq. 7). Among the clusters whose horizontal extent is at most 50 mm, the one with the most points gives the position of the connector: the target $\mathbf t$ is the centroid of that cluster. If no cluster of the requested color exists, the connector is reported absent and the stage stops without moving the arm further.

### 3.5 Close Views

For each cable, three views are taken around $\mathbf t$ (Eq. 8): one straight down and two tilted by 30° from the two sides along the fixture's long axis (azimuth 90° and 270°), each at a distance of 0.20 m. The camera orientation is the smallest rotation from the home orientation that points the optical axis at $\mathbf t$. A view is replaced by a milder alternative (tilt reduced to 70%, or distance increased to 1.2 times) if the fingertips would end less than 35 mm above the target or no inverse-kinematics solution exists within an 80° joint deviation. At each view the arm settles for 0.4 s, and five depth frames are median-combined. The arm then returns home, so the grasp is planned and executed from the home pose.

### 3.6 Connector Center in Each View and Averaging

In every close view, the colored region nearest to the image position of $\mathbf t$ is selected. Its 3-D points must lie within 40 mm of $\mathbf t$ horizontally, and at least 15 points are required. The center height $c_z$ is the median height of those points. The region's minimum-area rectangle in the image is then back-projected onto the horizontal plane at $c_z$ (Eq. 9), giving a rectangle with center $\mathbf m_i$, a long side $\ell_i$, and a short side $w_i$.

A tilted view displaces the estimated center toward its own camera side by about 7–10 mm, and the two sides are displaced in opposite directions (Section 5.3). The method therefore averages the centers of all views that see the connector (Eq. 10). The grasp is then planned from the first view that produces a plan, with its rectangle center replaced by the average. A cable seen in only one view is planned from that view.

### 3.7 Grasp Pose Generation

**Jaw direction.** The jaws close along a horizontal direction $\mathbf e_j=(\cos\varphi_c,\sin\varphi_c)$ fixed for each connector type in the base frame: along the fixture's long axis ($\varphi=93^\circ$) for USB-A and the power connector, and across it ($\varphi=3^\circ$) for the audio jack, whose barrel lies along the fixture. A fixed direction is used because the rectangle of a nearly square colored region has no reliable short side.

**Grasp height.** The height of the supporting surface $z_s$ is measured from the depth image: the heights of all points in a ring 12–35 mm around the connector are histogrammed in 3 mm bins, and the modal bin gives $z_s$ (Eq. 11). The estimate is accepted only within 4 mm of the nominal fixture height; otherwise the nominal value is used. The TCP is placed 5 mm above $z_s$, so the 25 mm pads cover the connector from the bottom up.

**Candidates.** Five pad positions are generated along the direction perpendicular to the jaw, from −6 mm to +6 mm around the rectangle center (Eq. 12), each with both jaw polarities. The opening is the short side of the rectangle plus 12 mm of clearance on each side. Candidates are ranked by a cost that favors the center position; in all recorded grasps the 0 mm shift ranked first.

**Grasp frame.** The approach axis is vertical (pointing down), the jaw axis is horizontal, and the pre-grasp and lift poses lie 60 mm and 80 mm above the grasp pose along the approach axis (Eq. 13).

### 3.8 Approach, Alignment, and Grasp Execution

*Feasibility.* Before the arm moves, every candidate is checked in a ranked order (Eq. 14): an inverse-kinematics solution for the pre-grasp pose seeded with the current joints, all joints at least 3° inside their limits, and straight Cartesian lines for the descent and the lift with no joint step larger than 0.1 rad per 5 mm and the TCP above the table floor. The two jaw polarities are equivalent for a symmetric parallel jaw, so the one that turns joint 6 less from its current angle is chosen. If no candidate is feasible, no motion is made.

*Execution.* The arm moves in joint space to the pre-grasp pose and the gripper opens to the planned width. The tool then descends along the straight line to the grasp pose, arriving at rest (Eq. 15). The gripper closes at a limited rate and stops when the finger lags the command (contact), then squeezes slightly and holds for 0.5 s. Finally the tool lifts 80 mm along the straight line.

### 3.9 Grasp Verification and Failure Handling

Two hold cues are measured after the lift and are recorded in the result:

- **Finger cue.** The grasp is counted as holding if the final finger position is short of the empty-closed position (Eq. 16).
- **Wrist-camera cue.** The depth between the fingertips is compared with the depth of the table in the lower image corners (Eq. 17).

In the final configuration these cues are recorded but do not stop the sequence (Section 5.4). Failures handled at run time are: no connector of the requested color found (the cable is reported absent and skipped), close views unreachable, no feasible candidate (no motion), a joint target outside its limits, and an arm that stops short of a target or faults (the sequence aborts). The task controller retries a failed pick once.

---

## 4. Mathematical Formulation

**Back-projection and cloud cleaning.** A depth value $Z$ at pixel $(u,v)$, with intrinsics $\mathbf K$ (focal lengths $f_x,f_y$, principal point $c_x,c_y$), gives a point in the camera frame and in the base frame:

$$\mathbf p_C=Z\,\mathbf K^{-1}\,[u,\,v,\,1]^{\top},\qquad \mathbf p_B=\mathbf R_{BC}\,\mathbf p_C+\mathbf t_{BC}.\tag{2}$$

Depth is the per-pixel median over $K$ frames, $\hat Z(u,v)=\operatorname{median}\{Z_k(u,v):Z_k(u,v)>0\}$. A pixel is dropped as a flying pixel if the depth range in its 3 × 3 neighborhood exceeds $\epsilon_Z$ (3 mm for the cloud, 4 mm for the colored points). Isolated points are removed: a point is kept if at least $k_{\min}$ other points lie within a radius $r$ (4 points within 3 mm for the cloud, 3 within 2 mm for the colored points). These steps remove the edge artifacts that glossy and dark surfaces produce.

$$\text{keep } \mathbf p \iff \bigl|\{\mathbf q\ne\mathbf p:\ \|\mathbf q-\mathbf p\|\le r\}\bigr|\ge k_{\min}.\tag{3}$$

**Color mask.** With $H\in[0,179]$, $S,V\in[0,255]$ the HSV channels of the image,

$$M_c(u,v)=\mathbb 1\!\left[H(u,v)\in\mathcal H_c\right]\,\mathbb 1\!\left[S(u,v)\ge S_c\right]\,\mathbb 1\!\left[V(u,v)\ge V_c\right],\tag{4}$$

where $\mathcal H_c$, $S_c$, and $V_c$ are the hue interval and the saturation and value floors of connector type $c$. The thresholds separate the connector from the wood and the white panel; a hue interval that wraps through 179 is used for reds.

**Blob decision for neighboring colors.** Let $\mathcal G$ be the set of pixels with $H\in[80,125]$, $S\ge100$, and $V\ge40$; it contains both green and blue. Grow $\mathcal G$ by a 9 × 9 dilation and let $\mathcal B_k$ be its connected components. Define the blob hue and size

$$\tilde h_k=\operatorname{median}\{H(u,v):(u,v)\in\mathcal B_k\cap\mathcal G\},\qquad N_k=|\mathcal B_k\cap\mathcal G|.\tag{5}$$

The blob counts for connector $c$ if $\tilde h_k\in[\underline h_c,\overline h_c]$ (green $[0,97]$, blue $[100,179]$) and $N_k\ge N_c$ (60 px green, 100 px blue). The final mask is $M'_c=M_c\cap\bigcup_{k\ \text{accepted}}\mathcal B_k$. This assigns the edge pixels of the blue connector to their blob, whose median hue lies above 100, instead of to the green mask.

**Table plane.** RANSAC finds the plane $\mathbf n^{\top}\mathbf p+d=0$ with the most inliers $|\mathbf n^{\top}\mathbf p+d|<\tau$ ($\tau=3$ mm, 800 hypotheses), and the normal is refitted to all inliers by singular value decomposition. The height above the table of a point is

$$h(\mathbf p)=\mathbf n^{\top}\mathbf p+d.\tag{6}$$

Colored points with $3\ \text{mm}<h<80\ \text{mm}$ are the candidates for the connector.

**Clustering and target.** DBSCAN with radius 3 mm and at least 15 points per core groups the candidate points into clusters $C_j$. Let $\mathcal C^\ast$ be those clusters whose horizontal extent $\operatorname{ext}_{xy}(C)\le50$ mm. The target is the centroid of the largest of them:

$$\mathbf t=\frac{1}{|C^\ast|}\sum_{\mathbf p\in C^\ast}\mathbf p,\qquad C^\ast=\arg\max_{C\in\mathcal C^\ast}|C|.\tag{7}$$

This gives the position of the connector for the close views and discards same-colored objects that are larger than a connector.

**Close-view camera pose.** For azimuth $\alpha$ (from $+x$ toward $+y$), tilt $\theta$ from the vertical, and distance $d$, the camera center and optical axis are

$$\mathbf c_v=\mathbf t+d\begin{bmatrix}\sin\theta\cos\alpha\\ \sin\theta\sin\alpha\\ \cos\theta\end{bmatrix},\qquad \mathbf e_z=\frac{\mathbf t-\mathbf c_v}{d},\tag{8}$$

and the orientation is the smallest rotation from the home orientation $\mathbf R_0$ that aligns its optical axis $\mathbf e_0=\mathbf R_0\hat{\mathbf z}$ with $\mathbf e_z$: $\mathbf R_v=\mathbf R(\hat{\mathbf a},\gamma)\,\mathbf R_0$ with $\hat{\mathbf a}=\mathbf e_0\times\mathbf e_z/\|\mathbf e_0\times\mathbf e_z\|$ and $\gamma=\arccos(\mathbf e_0\cdot\mathbf e_z)$. The tool pose that realizes it is $\mathbf T_{BT}=\mathbf T_{BC}\,\mathbf T_{TC}^{-1}$, from Eq. (1). The nominal views are $(\alpha,\theta)=(0^\circ,0^\circ),(90^\circ,30^\circ),(270^\circ,30^\circ)$ with $d=0.20$ m. Aiming every view at $\mathbf t$ keeps the connector near the image center, and a minimal rotation avoids wrist spin.

**Connector center in one view.** Let $P_i$ be the colored 3-D points of view $i$ within 40 mm of $\mathbf t$. The height is $c_{i,z}$, the third coordinate of the coordinate-wise median of $P_i$. For each corner pixel $(u_j,v_j)$, $j=1,\dots,4$, of the minimum-area rectangle of the region, the viewing ray is intersected with the horizontal plane at $c_{i,z}$:

$$\mathbf q_j=\mathbf t_{BC}+\mathbf r_j\,\frac{c_{i,z}-t_{BC,z}}{r_{j,z}},\quad \mathbf r_j=\mathbf R_{BC}\,\mathbf K^{-1}[u_j,v_j,1]^{\top},\qquad \mathbf m_i=\frac14\sum_{j=1}^{4}\mathbf q_j.\tag{9}$$

The edges $\mathbf q_{j+1}-\mathbf q_j$ give the rectangle's side lengths $\ell_i\ge w_i$ and its axes. The rectangle is fitted to the image rather than to the 3-D points because the depth on the glossy connectors distorts the points' principal axes.

**Averaged center.** Let $\mathcal V$ be the set of close views in which the connector is seen, $|\mathcal V|\ge2$:

$$\bar{\mathbf m}=\frac1{|\mathcal V|}\sum_{i\in\mathcal V}\mathbf m_i.\tag{10}$$

The plan from view $j$, the first with a valid plan, replaces its rectangle center $\mathbf m_j$ by $\bar{\mathbf m}$. If each view $i$ is modeled as $\mathbf m_i=\mathbf m^\ast+\mathbf b_i+\boldsymbol\varepsilon_i$ with a bias $\mathbf b_i$ pointing toward the camera side, equal and opposite biases of the two tilted views cancel in the mean. The data in Section 5.3 are consistent with this model, but the cause of the bias is not established.

**Support height and grasp height.** Let $\mathcal P_s$ be the depth points whose horizontal distance to $\mathbf c_{xy}$ lies in $[12,35]$ mm and whose heights satisfy $z_T+15\ \text{mm}<p_z<c_z-2\ \text{mm}$, where $z_T$ is the table height. With 3 mm bins, let $\mathcal M$ be the modal bin:

$$\hat z_s=\operatorname{median}\{p_z:\mathbf p\in\mathcal P_s,\ p_z\in\mathcal M\},\qquad z_s=\begin{cases}\hat z_s,&|\hat z_s-z_{\rm nom}|\le4\ \text{mm}\\ z_{\rm nom},&\text{otherwise,}\end{cases}\qquad z_g=z_s+\delta,\tag{11}$$

with the nominal fixture height $z_{\rm nom}=-12$ mm and the tip clearance $\delta=5$ mm. The surface beside the connector is the most frequent height in the ring, so the mode gives the fixture top without the connector body. The acceptance test guards against the several-millimeter scatter of the depth.

**Pad positions.** With jaw direction $\mathbf e_j$ and its horizontal normal $\mathbf e_\perp$, candidate $k$ has

$$\mathbf p_k=\begin{bmatrix}\bar{\mathbf m}+o_k\,\mathbf e_\perp\\ z_g\end{bmatrix},\quad o_k\in\{-6,-3,0,3,6\}\ \text{mm},\quad |o_k|\le o_{\max}=\min\!\left(6\ \text{mm},\,\tfrac{\ell_\perp}{2}-\tfrac{w_f}{2}\right),\tag{12}$$

where $\ell_\perp$ is the rectangle side along $\mathbf e_\perp$ and $w_f=6.0$ mm is the pad width. The opening is $W_o=w+2\mu$ with the rectangle's short side $w$ and the clearance $\mu=12$ mm, which must not exceed the maximum opening. The cost is $J_k=\pi+0.3\cdot0.5\,|o_k|/o_{\max}$ with $\pi=0$ for the preferred family (jaw along the shorter side) and 0.5 otherwise. Pads that are centered on the rectangle cover the most of the connector.

**Grasp frame and waypoints.**

$$\mathbf z_G=\begin{bmatrix}0\\0\\-1\end{bmatrix},\quad \mathbf y_G=\sigma\,\begin{bmatrix}\mathbf e_j\\0\end{bmatrix},\quad \mathbf x_G=\mathbf y_G\times\mathbf z_G,\quad \mathbf T_{BG}=\begin{bmatrix}\mathbf x_G&\mathbf y_G&\mathbf z_G&\mathbf p\\ \mathbf 0^\top&&&1\end{bmatrix},\tag{13}$$

$$\mathbf p_{\rm pre}=\mathbf p-s_p\,\mathbf z_G,\qquad \mathbf p_{\rm lift}=\mathbf p-s_l\,\mathbf z_G,\qquad s_p=60\ \text{mm},\ s_l=80\ \text{mm},$$

where $\sigma=\pm1$ is the jaw polarity. The pre-grasp lies above the grasp because $\mathbf z_G$ points down. The tool pose that places the TCP at $\mathbf T_{BG}$ is $\mathbf T_{BT}=\mathbf T_{BG}\,\mathbf T_{TG}^{-1}$, with $\mathbf T_{TG}$ the fixed TCP transform (35 mm along the tool axis).

**Feasibility and polarity.** For candidate polarity $\sigma$, let $\mathbf q_{\rm pre}(\sigma)$ be the inverse-kinematics solution of the pre-grasp pose seeded at the current joints $\mathbf q_0$. The polarity is feasible, $\sigma\in\mathcal F$, if $|q_{{\rm pre},j}|\le q_j^{\max}-3^\circ$ for all joints, the Cartesian lines for descent and lift (5 mm steps) have joint steps $\|\Delta\mathbf q\|_\infty\le0.1$ rad, and the TCP stays above the floor ($z_T-5$ mm):

$$\sigma^\ast=\arg\min_{\sigma\in\mathcal F}\ \bigl|q_{{\rm pre},6}(\sigma)-q_{0,6}\bigr|.\tag{14}$$

The jaw polarities produce the same closure, so the shorter wrist rotation is chosen; the limits keep the wrist away from a joint-limit fault.

**Time law.** A move from $\mathbf q_0$ to $\mathbf q_1$ of duration $T$ follows

$$\mathbf q(t)=\mathbf q_0+(\mathbf q_1-\mathbf q_0)\bigl(10\tau^3-15\tau^4+6\tau^5\bigr),\quad \tau=t/T,\tag{15}$$

which starts and ends with zero velocity and acceleration and reaches a peak of 1.875 times the average speed. The duration is $T=\max\{T_{\min},\,\Delta q_{\max}/\omega,\,1.875\,\Delta q_{\max}/\omega_{\rm pk}\}$, with $\omega=25^\circ$/s and $\omega_{\rm pk}=60^\circ$/s; straight lines use 0.05 m/s with $T_{\min}=1.5$ s. The descent therefore arrives at the grasp pose at rest.

**Contact detection.** The gripper command $g_{\rm cmd}(t)$ ramps smoothly toward the closed position. Contact is declared when the measured finger position lags the command by more than 5% of the full range for three consecutive 40 ms steps; the gripper then adds a squeeze of 4% of the range and holds for 0.5 s.

**Hold cues.**

$$\text{finger cue:}\quad g_{\rm final}<0.975\,g_{\rm closed};\tag{16}$$

$$\text{camera cue:}\quad \tilde Z_{\rm tips}<0.20\ \text{m}\ \ \wedge\ \ \tilde Z_{\rm table}-\tilde Z_{\rm tips}>0.08\ \text{m},\tag{17}$$

where $g_{\rm closed}$ is the empty fully closed position (0.81 rad), $\tilde Z_{\rm tips}$ is the median depth in an image window between the fingertips, and $\tilde Z_{\rm table}$ is the median depth in the two lower image corners. A held connector stays close to the lens between the fingertips while the table is farther away.

---

## 5. Experimental Evaluation

### 5.1 Data and Protocol

All results come from development runs on the physical robot between 1 and 6 December 2026, in which the three connectors were grasped one after another and then passed to the insertion stage. The parameters (color ranges, view averaging, hold-cue handling) were revised during these runs. **There was no pre-registered trial set and no instrumented measurement of the connector position or of the hold.** Grasp success in the final runs rests on the operator's direct observation, which was not logged separately. The results below are therefore descriptive; no localization error against ground truth or confidence interval is given.

The record contains 78 grasp attempts: 65 reached execution; 7 stopped at the color stage because no marker of the requested color was found (the cause of each was not separately verified; a white-balance change that moved the color ranges was one cause), 1 stopped before the scan (the arm did not return to its home pose), and 5 were interrupted before the color stage ended.

### 5.2 Metrics Used

- **Planning consistency**: the horizontal distance between the planned grasp center and the multi-view scan estimate $\mathbf t_{xy}$ of the same connector (Section 3.4). The scan estimate stacks six oblique views, which have biases in different directions; it is a reference for consistency, not a measurement of truth.
- **Inter-view distance**: the distance between the connector centers estimated from the left and the right close view.
- **Stage times**: time of the colored scan and close views, the planning, and the execution (approach, closure, lift).
- **Hold cues**: finger cue and camera cue (Section 3.9), reported as recorded.

### 5.3 Results

**Close-view consistency.** The left and right tilted views disagree on the same connector by a median of 15.6 mm (USB-A, $n=15$), 18.2 mm (audio, $n=16$), and 20.7 mm (power, $n=21$). Each tilted view is displaced toward its own camera side, and the top-down view is available only for USB-A (first view in 12 of 15 picks) and sometimes for power (6 of 21); it never saw the audio connector.

**Effect of the averaging (Table I, Fig. 8).** Using the first view that sees the connector (as in the earlier version of the method), the planned grasp center was 5.6, 9.2, and 8.7 mm on average from the scan estimate; with the mean over the views that see the connector, the distances were 1.9, 2.0, and 3.5 mm. The averaged center was closer in 50 of 52 picks. Picks whose plan used a fragment are included in this table (the earlier statement that they are excluded does not apply).

| Connector | Picks | First view, mean (max) | Mean of views, mean (max) |
|---|---|---|---|
| USB-A | 15 | 5.6 (10.6) mm | 1.9 (3.5) mm |
| Audio | 16 | 9.2 (10.7) mm | 2.0 (3.0) mm |
| Power | 21 | 8.7 (12.7) mm | 3.5 (5.0) mm |
| All | 52 | 7.9 mm | 2.6 mm |

*TABLE I. Distance of the planned grasp center to the multi-view scan estimate. Reference: the six-view scan estimate (not ground truth). The 52 picks are those with a stored scan estimate and at least two close views.*

**Colored region size.** The median fitted rectangles are 10.5 × 7.9 mm (USB-A), 15.1 × 6.6 mm (audio), and 34.3 × 21.3 mm (power).

**Stage times (Table II, 65 executed grasps, before the speed-up of the arm).**

| Stage | Median | Range |
|---|---|---|
| Scan, localization, three close views | 50.9 s | 43.1–55.2 s |
| Grasp planning | 2.5 s | 0.6–3.3 s |
| Approach, closure, lift (execute) | 11.4 s | 10.7–16.5 s |
| Total per connector | 64–67 s | |

*TABLE II. Time per connector.*

**Hold cues and outcomes.** Of the 65 executed grasps in the whole record, 60 were reported as held and 5 were rejected by a hold gate that was active in the earlier runs (audio 4, power 1). In the 60 executed grasps in which the cues were logged, the finger cue was never positive, including for USB-A and power connectors that were then carried to the socket. The camera cue was positive in 51 of 60 (USB-A 19 of 19, power 23 of 26, audio 9 of 15). Neither cue is reliable for these thin connectors, and neither is an independent measurement of whether the connector was held. The gate was therefore removed; the cues remain recorded.

**Late runs (grasp outcome).** In the last 19 attempts (the 13 runs of 6 December from 19:00 on, after the colour ranges and the view average had been set), 16 reached execution; 3 did not (one cable not found, two interrupted before the colour stage ended). All 16 executed grasps closed on the connector and completed the lift (power 9, audio 4, USB-A 3). The operator, who watched these runs, reports that no grasp failed in the final runs; this is an observation, not a logged measurement, and the 16 form a small sample (Wilson 95% lower bound for 16 of 16: 80%). Median time per connector 65 s (stage medians: 51.0 s scan and close views, 2.6 s planning, 11.4 s execution). The five grasps rejected in the whole record were rejected by the earlier hold gate; four of them were audio grasps, for which the camera cue is unreliable (Section 5.4), so they are not evidence of failed grasps.

**Final configuration.** After all three connectors were set to use the view average (two complete runs, six grasps), all six grasps were reported as held (camera cue positive in five; the audio jack of the second run was negative). No independent measurement of the hold exists, and the outcome of the subsequent insertion stage is not evaluated here.

**Failures.**
- *Colored-region fragments.* In 9 of the 65 executed plans (power 5 of 27, audio 3 of 19, USB-A 1 of 19) the fitted rectangle was shorter than 20, 10, and 8 mm respectively (a size chosen here as a fragment criterion), instead of the whole connector. In such cases the center and the opening are computed from a part of the connector. A likely cause is fragmentation of the color mask on dark or shaded surfaces; this was not verified.
- *Color mismatch.* A change of the camera's automatic white balance shifted the hue of the colored markers out of the configured ranges; one early run (three cables) failed to detect any marker.
- *Wrong connector.* In one run with no green connector present, the shaded edge of the blue connector was taken as green; this prompted the blob-level decision of Section 3.3.

### 5.4 Limitations

1. **No ground truth and no instrumented success measure.** Absolute positioning accuracy was not measured; grasp success in the late runs is the operator's observation on a small sample (16 grasps).
2. **Dependence on the scan estimate.** The reference of the consistency metric shares the same kinematics and hand–eye calibration.
3. **Calibration.** The hand–eye held-out error is 4.9–8.3 mm and the tilted views disagree by 15–21 mm; the averaging cancels only the part of the error that is opposite in the two tilted views.
4. **Color dependence.** The ranges depend on the lighting and on the camera's color processing; a fixed white balance moved all colors out of their ranges.
5. **Fixed jaw direction.** The jaw direction is fixed per connector type and assumes the fixture orientation and the connector orientation (the audio barrel lies along the fixture); a rotated connector would not be handled.
6. **Single-view geometry.** The size, height, and opening still come from the first view that gives a plan; fragments of the colored region corrupt them.
7. **No collision model for neighbors.** The approach is vertical and the neighboring connectors are not treated as obstacles; the 12 mm opening clearance and the 50 mm pitch were sufficient in the recorded runs.
8. **Hold verification.** Both implemented cues are weak for thin connectors.

**Proposed, not implemented.** (i) Comparing the closed jaw width with the expected width of each connector as an independent hold check. (ii) Normalizing each image by the white panel before color classification: on one pair of saved frames this reduced the hue difference of the green sticker between two camera states from 26 to 6 units; it was not tested further. (iii) Rejecting views whose rectangle is much smaller than the connector's expected size before averaging.

---

## 6. Algorithm

**Algorithm 1: Colored-region grasp of connector $c$**

```
Input : connector identity c, home pose, search region, calibration T_TC, K
Output: executed grasp, estimate of the connector position, hold cues

 1  Move to home; open gripper
 2  for each recorded scan pose (6 within limits):
 3      move; take the median of 3 depth frames and the color image
 4      T_BC <- T_BT T_TC                                         (1)
 5      cloud <- backproject, remove flying pixels, voxelize, remove outliers   (2),(3)
 6      colored points <- backproject pixels of mask M'_c          (4),(5)
 7  Stack clouds; fit table plane by RANSAC                        (6)
 8  Keep colored points 3-80 mm above the table, inside the search region
 9  Cluster (DBSCAN); choose the largest cluster with extent <= 50 mm; t <- centroid   (7)
10  if no cluster: report c absent and stop
11  for each close view (alpha, theta) in {(0,0), (90,30), (270,30)}, d = 0.20 m:
12      compute camera pose; if the fingertips are too low or IK fails use a milder alternative   (8)
13      move; settle 0.4 s; take the median of 5 depth frames and the color image
14  Return to home
15  for each view i:
16      P_i <- colored points near t (<= 40 mm) in the blob nearest the image of t
17      if |P_i| >= 15: c_i <- median(P_i); fit the minimum-area rectangle; m_i <- its center on z = c_iz   (9)
18  m_bar <- mean of m_i over the views that see c                 (10)
19  j <- first view with a plan; replace m_j by m_bar
20  z_s <- mode of the ring heights around the connector, accepted within 4 mm of nominal   (11)
21  Build candidates (5 pad shifts x 2 jaw polarities) with jaw direction e_j(c), opening w + 24 mm   (12),(13)
22  for each candidate, in cost order:
23      check IK, joint limits, descent and lift lines for both polarities   (14)
24      if feasible: choose the polarity with the smaller joint-6 turn; break
25  if no candidate is feasible: stop without moving
26  Move to the pre-grasp pose (60 mm above); open to the planned width
27  Descend along a straight line to the grasp pose, arriving at rest   (15)
28  Close until contact; squeeze; hold 0.5 s
29  Lift 80 mm along a straight line
30  Measure finger cue and camera cue                              (16),(17)
31  Report; hand the grasped connector to the insertion stage
```

---

## AUTHOR NOTES (not paper text)

### Figures proposed, with the assets that exist

All paths are relative to the `Grasp/` folder of the report folder.

| Fig. | Content | Existing asset | Proposed caption |
|---|---|---|---|
| 1 | Experimental setup photographs | `images/setup/crib_from_home_pose_20261206.png` (fixture with the three connectors, seen from the home pose); `images/setup/socket_board_photo_20261121.png` (socket board). **No photograph shows the whole arm, camera, and fixture together;** the draft's setup figure was not found | "Test bed. Left: the connector fixture with the USB-A, power, and audio connectors seen by the wrist camera from the home pose. Right: the socket board used by the insertion stage." |
| 2 | Coordinate frames | **To be drawn.** Frames $\{B\},\{T\},\{C\},\{G\}$ with $\mathbf T_{BT}$, $\mathbf T_{TC}$, $\mathbf T_{BC}$, the TCP offset, the search region, and the fixture axis | "Coordinate frames of the grasping system. The camera pose is the product of the tool pose and the hand–eye transform; the grasp frame is at the fingertips with the approach axis pointing down." |
| 3 | Pipeline flowchart | `figures/fig_pipeline_flowchart.png` (generated) | "Grasping pipeline. A coarse localization from a multi-pose scan is refined by three close views; the grasp is fitted from the colored pixels and executed along vertical lines." |
| 4 | Color detection | `figures/fig_colour_segmentation.png` (generated) | "(a) Masks of the three connectors in one wrist-camera frame. (b) Hue of the green sticker and the blue connector pixels in four scan views: the two colors overlap in a narrow band, which the blob-level decision rejects." |
| 5 | Localization | `plots/point_clouds/run193451_power_scan_cloud.png` (and the audio and USB-A versions) | "Coarse localization. Merged scan around the fixture (top and side views), the colored points, the chosen cluster, and the search region; the star marks the estimated connector position." |
| 6 | Grasp pose | `plots/grasp_overlays/run193451_*_plan_grasp_overlay.png`; `plots/point_clouds/run193451_*_plan_cloud.png` | "Planned grasp. Left: close view with the colored region, the scan position, and the finger pads drawn to scale at fingertip height. Right: close-view points with a side slice along the jaw showing the pad height against the connector." |
| 7 | Execution | `figures/fig_execution_sequences.png` (generated from the wrist-camera video); the three source videos in `videos/` | "Execution of a grasp for each connector: approach, descent, closed gripper, and after the lift." |
| 8 | Planning consistency | `figures/fig_planning_accuracy.png` (generated; data in `data/planning_error_per_pick.csv`) | "Distance of the planned grasp center to the multi-view scan estimate, for the first close view and the mean of the views (52 picks)." |
| 9 | Calibration consistency (optional) | `plots/calibration/scan_table_height_per_view_20261107.png`, `.../scan_table_tilt_per_view_20261107.png` | "Table height and plane tilt fitted in each view of an early scan." |

### Evidence summary

| Claim | Evidence file in this folder |
|---|---|
| 78 grasp attempts, 65 executed, outcomes, stage times, hold cues | `data/pick_outcomes_20261201_to_20261206.csv` |
| Planning consistency, inter-view distance (52 picks) | `data/planning_error_per_pick.csv`, `figures/fig_planning_accuracy.png` |
| Parameters used | `data/config_snapshot/` (grasp, connector, finger, and calibration settings) |
| Hand–eye held-out error | `data/config_snapshot/camera_calibration_values_20261119.yaml` |
| Execution sequences | `videos/run193451_*_wrist_camera.mp4`, `videos/run194305_*_wrist_camera.mp4` |

The implementation references, the statistics method, and the open questions are in `internal/`.
