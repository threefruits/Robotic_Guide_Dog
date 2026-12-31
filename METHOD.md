# Planning methods and simulation assumptions

Each section uses the equation numbering of its paper. This independent C++ and acados implementation uses the linked papers and the simulation assumptions documented below.

## Hybrid leash planner

Equation numbers refer to Xiao et al., [Robotic Guide Dog, arXiv v2](https://arxiv.org/pdf/2103.14300). The formulation is in [model/generate.py](model/generate.py), with an independent C++ plant in [src/model.hpp](src/model.hpp). The simulation holds the C++ controller's first command for one optimized interval, measures the new state and solves again.

### State and rates

Write $q=(x,y,\theta,\phi,l)$, $u=(v_x^B,v_y^B,\omega)$, $r=(x,y)$ and $a=\theta-\phi$. The vector $e=(\cos a,\sin a)$ points from the human to the robot. Eq. (1) gives the human position $h=r-le$. In the code, $p$ is the radial velocity and $c$ is the signed transverse component.

$$
v=R(\theta)v^B,\qquad
p=v_x^B\cos\phi-v_y^B\sin\phi,\qquad
c=v_x^B\sin\phi+v_y^B\cos\phi .
$$

The [acados model](model/generate.py) and [C++ plant](src/model.hpp) use the same signed transverse velocity and the reported gains $\alpha=(0.8,0.8,0.6,0.8)$.

| Mode | Robot velocity | Yaw rate | Relative angle rate | Separation |
|---|---|---|---|---|
| Taut | $(\alpha_x v_x,\alpha_y v_y)$ | $\alpha_\theta\omega$ | $\dot\phi=\alpha_\theta\omega-\alpha_\phi c/l_0$ | $l=l_0$ |
| Slack | $v$ | $\omega$ | $\dot\phi=\omega-c/l$ | $\dot l=p$ |

The relative angle rate follows from the geometry of Eq. (1). Differentiating the human position gives

$$
\dot h=\dot r-\dot l\,e-l(\dot\theta-\dot\phi)e_\perp,\qquad e_\perp=(-\sin a,\cos a).
$$

When the leash is slack, $\dot r=p\,e+c\,e_\perp$. Substituting the slack rates gives $\dot h=0$, including during pure robot rotation. When the leash is taut, the person moves along the leash. The [dynamics tests](tests/checks.cpp) check both properties. The replay interpolates the endpoints in world coordinates between samples.

### Mixed-integer local planning

[The acados OCP](https://docs.acados.org/problem_formulation/index.html) handles continuous decisions. [src/local.cpp](src/local.cpp) enumerates all $2^5$ binary mode sequences, discarding those that start taut when the measured length is short. Each sequence fixes $s_k$ as an exact zero or one. The continuous decisions are the five physical states, body commands, a force per interval, and a common free step size $\tau=t/N$. A sixth constant state carries $\tau$ across the horizon. Normalizing each interval to unit duration and multiplying the dynamics by $\tau$ preserves the unscaled stage sum. The optimizer uses 3-stage Gauss–Legendre implicit collocation, multiple shooting, SQP, Hessian projection, merit backtracking and full-condensing HPIPM.

Four independent acados solver instances run concurrently. The lowest-cost validated candidate is selected in deterministic order. A shorter initial shooting guess is tried if the first pass produces none. The solver must report success. Continuous subproblems are nonconvex, so enumeration does not certify a globally optimal solution.

#### Force and mode guards

Equations (5), (7)–(9) and (11) give the fitted force and admissible interval, in newtons.

$$
\hat F_k=109.8p_k+15.85,\qquad
\hat F_k-15.06\le F_k\le\hat F_k+15.06 .
$$

$F$ is a decision variable, scaled by 100 inside acados. Taut requires $p_k\ge0$, $F_k\ge12$ N and a fully extended leash. Slack uses $F_k\le11.9999$ N, representing the strict threshold with a $10^{-4}$ N offset. For $p_k<0$, the minimum admissible nonnegative force is below threshold whenever the band is feasible. Each net force coefficient in the chosen objective is positive, so that branch also admits its minimum-force choice within the slack bound. A slack-to-taut transition enforces $l=l_0$ at the shared node. The length cannot instantaneously jump to full extension. Taut dynamics keep $l$ fixed. A post-integration error under 0.05 mm at full extension is snapped to the bound.

#### Cost

The weighted control and terminal terms in Eq. (10) are interpreted as quadratic forms. The cost used by the solver and independently recomputed by C++ is

$$
(q_N-q_*)^\top Q_* (q_N-q_*) + S_tN\tau+
\sum_{k=0}^{N-1}\left[u_k^\top Q_u u_k + S_F F_k +
 S_l(l_0-l_k)+S_{\Delta F}(F_{k+1}-F_k)\right].
$$

The force change in Eq. (10) is signed and telescopes. With the last input held, $F_N=F_{N-1}$, its total is $S_{\Delta F}(F_{N-1}-F_0)$. Thus it does not penalize intermediate oscillations. The generated cost uses endpoint coefficients. The C++ check sums individual differences. The terminal state is a soft target.

### Obstacles, mapping and routing

- **Local only.** The controller receives five disks and the boundary. A lateral offset initializes the shooting variables if a disk blocks the direct line. The objective always targets the final pose.
- **Tight turn.** Two full-length waypoints lead east into a capped pocket and then north through the opening. A bent initial guess helps the solver negotiate the corner. After a slack action, the next solve starts from the shifted forecast. The optimizer selects the mode sequence. The [three snapshots](output/geometric/junction/switches.png) show the person waiting while the robot turns. The dashed rope is schematic. Only the endpoints are modeled.
- **LiDAR.** [src/world.cpp](src/world.cpp) casts 720 rays over 360° to 4.5 m, keeping the nearest wall or disk hit. The corridor survey places virtual scans on a coarse free-space grid. Endpoints populate 4 cm occupied cells. Adjacent collinear returns are merged into axis-aligned wall segments. A fresh scan is fused before each local solution. The replay also samples scans at approximately 10 Hz between decisions. The sensor is noiseless with known pose and ignores the robot-human pair. Local-scene LiDAR is for visualization.
- **A*.** [src/global.cpp](src/global.cpp) searches the reduced $(x,y,\phi)$ lattice using 0.5 m, 0.25 m and $\pi/8$ increments including zero components. Eq. (14) accumulates squared step lengths. Eq. (15) adds squared goal errors and $\lambda(1-\cos(\theta-\theta_g))$. This heuristic need not be admissible. The search integrates $da=e_\perp^\top dr/l_0$ in steps of at most 5 cm and reconstructs $\theta=a+\phi$. It retains distinct incoming bearings at a reduced node. The edge check allows 3 cm of projection tolerance and adds 3.6 cm for map discretization. The local target lies up to 1.52 m ahead.
- **Collision checks.** For each body, Eqs. (12)–(13) require distance to the obstacle surface of at least its radius plus margin. A wall uses the closest point of a segment. The optimizer enforces a 5 cm margin plus a 2.8 cm discretization allowance at the shooting nodes and at a predicted midpoint of each interval. It includes up to nine features per node, enough for all obstacles in the local, junction and door scenes. For a larger scan map the initial guess selects the nearest nine features at each node. The independent C++ rollout checks all features with 12 RK4 steps per interval. In the three hybrid scenes, actual motion is sampled at least 60 times per second against simulator truth. The hybrid tests replay the selected forecasts with 80 RK4 steps per interval and a 1 µm integration tolerance. The plant checks the full 5 cm margin. The paper's two-body constraints do not guarantee clearance for a flexible leash or model snagging.

### Hybrid simulation assumptions

[Settings](model/settings.json) distinguish the dimensions and tuning choices from the paper's fitted gains, force coefficients, threshold and lattice increments. The 1.10 m leash, 0.24 m robot radius and 0.26 m human radius give a total taut extent of 1.60 m. The split, weights, bounds, sample counts, lookahead and tolerances were selected for these simulations. The corridor is 10.5 × 5.5 m with a 1 m upper opening. The supplied image is a layout reference, without a metric calibration.

Arrival requires robot and human position errors under 8.5 cm and 16 cm respectively, with yaw and relative-angle errors under 0.22 rad. The goal is evaluated after complete control intervals. The replay plots the optimized force held over each interval. Estimated physical tension, gait control, AMCL, RGB-D tracking, SLAM pose estimation and hardware disturbances are outside this planar simulation. The trajectories and timings are new simulation results.

## Comfort-based guidance

This implementation follows Chen et al., [Quadruped Guidance Robot for the Visually Impaired: A Comfort-Based Approach](https://arxiv.org/pdf/2203.03927), Sec. III. It uses two discrete acados OCPs in [model/comfort.py](model/comfort.py) and a C++ controller in [src/comfort_mpc.cpp](src/comfort_mpc.cpp). The paper reports CasADi with IPOPT. The acados version uses SQP with Gauss–Newton Hessians, nonlinear least squares and full-condensing HPIPM.

### State, geometry and transitions

Let $h,d\in\mathbb R^2$ be the person and robot centers, $\theta$ the yaw, $a$ the angle of traction and $e_a=(\cos a,\sin a)$. The rope runs from $h$ to the rear attachment $d-d_{cf}e_\theta$. The traction vector is $\mathbf F=F e_a$ with $F>0$. Equations (1) and (3) give

$$
d=h+l e_a+d_{cf}e_\theta,\qquad
h_{k+1}=h_k+q_k(\alpha F_k+\beta)e_{a_k}T.
$$

The discrete state $q$ is 0 for standing and 1 for walking. Define $\Delta F_k=F_{k+1}-F_k$ from the scalar force magnitudes. The exact transition used after each human step is given by Eq. (2).

| Current state | Condition for walking next |
|---|---|
| Stand | $\Delta F_k\ge\delta_F T$ **or** $F_k\ge F_{th}$ |
| Walk | $\Delta F_k\ge-\delta_F T$ **and** $F_k\ge F_{th}$ |

The gait update tests the **current** force. In the H2 run, $F(14.4)=8.99999$ N falls just below the 9 N threshold. The next state is standing at 14.8 s even though the force has risen to 11.342 N. This value is above threshold, so walking resumes at 15.2 s. The pause is sensitive to the strict inequality and numerical tolerances.

### Planning and actuation

1. [Human route search](src/comfort_path.cpp) uses a heap over position and heading bins. The generated human step has length 0.28 m with heading changes of $0,\pm\pi/8$. Both the incremental cost and heuristic use the Euclidean norm of the pose difference with wrapped heading (Sec. III-E). Each edge must pass a four-layer breadth-first search over connected robot poses. It interpolates the human step, tries neighboring rope lengths and yaw offsets, and checks intermediate poses against the obstacles. A single arriving robot configuration is retained for each accepted node. The search is approximate.
2. The human solver carries $(h,F,a,l,\theta)$ and optimizes increments of the last four quantities. The cost is Eq. (4a) with the two-dimensional force difference in the smoothness term and the scalar difference in the spring term.

$$
J_h=\|h_N-h_{\rm target}\|^2_{Q_{ht}}+
\sum_{k=0}^{N-1}\left(
\|h_k-h_k^*\|^2_{Q_h}+
\|\mathbf F_{k+1}-\mathbf F_k\|^2_{Q_F}+
w_{\theta}(1-\cos\Delta\theta_k)+
w_l(K\Delta l_k-\Delta F_k)^2\right).
$$

The target is the end of a moving preview of the human path. The nominal reference speed is the fitted walking speed at 15 N. Within 12 cm of a bend exceeding 0.36 rad the reference speed is halved. This time parameterization is a simulation choice. Only Eq. (2) changes the gait. Force, length, angular-change and alignment bounds implement (4f–i). For (4d) the robot position at $k+1$ uses $h_{k+1}$ and the traction, length and yaw at $k$. One human disk and two robot disks enforce (4j–k) against the nearest points on the walls. The human OCP uses the positions in (4c–d) for collision checks. The tracking OCP evaluates the robot at its own time steps. Both use the same 5 cm margin with no additional tracking allowance.

C++ branches on the inequalities in Eq. (2). Predicted strict inequalities use a $10^{-5}$ N separation. Inclusive thresholds retain equality. The actual state transition and candidate validation use the published tests. The final $q_N$ follows from the resulting force sequence. Infeasible intervals are removed. The planner bounds the minimum cost using required scalar force changes and the maximum distance the person could cover in the remaining walking steps. It skips a branch if that bound cannot improve the incumbent. C++ verifies the rollout and independently sums Eq. (4a) for comparison with acados.

3. For Eq. (5) the second solver tracks the interpolated robot reference from Eq. (1). It uses $\tilde d=(d_x,d_y,\theta)$, body velocity $u=(v_x,v_y,\omega)$ and
$\tilde d_{k+1}=\tilde d_k+D R_z(\theta_k)u_kT_d$.
The objective sums pose error and input effort over $M$ stages. $D$ is identity while standing. The human forecast is fixed by stage one. Stage two constrains both robot disks and issues only its first velocity command. The tracker imposes no extra velocity bounds. A new tracking OCP runs at every robot tick.
4. [The simulated spool](src/comfort_sim.cpp) applies Hooke's law $F=K\max(0,l-l_{\rm rest})$. A velocity PID with inverse-spring feed-forward winds or releases string to follow a linear force ramp. The simulated motor is ideal apart from its velocity limit. Human planning runs at 2.5 Hz, robot tracking at 12.5 Hz and the motor at 200 Hz in simulation time. The force and direction at the start of a human step govern that step's motion. The final spring force governs the next transition.

### Observation, calibration and scope

A synthetic acceleration trial supplies noisy force and speed pairs with the motor disengaged. Both series are low-pass filtered before fitting a line by least squares. Fig. 7 supplies the simulated responses H1 $(0.0105,-0.0290)$ and H2 $(0.0278,0.0444)$. The planner receives the fitted values. [The five-state UKF](src/observer.hpp) follows Eqs. (6–8) with $\kappa=1$, diagonal noise covariances and simulated measurements $(l,a-\theta,d_x,d_y,\theta)$. The filter supplies the poses used for replanning. LiDAR scans are logged. This scene uses a known map and synthetic pose and geometry measurements in place of live mapping and camera perception.

The two openings are 1.10 m and 1.30 m wide, as in Fig. 8. Their placement, the tuning values in [model/comfort.json](model/comfort.json), sensor perturbations, motor model and stopping tolerances are simulation choices. The route ends within 16 cm of the requested nominal goal. Arrival requires a standing person within 18 cm of that goal. Summary metrics include RMS force rate, RMS traction bearing rate, time over the force limit and gait changes. The bearing rate is a proxy for heading rate. We omit the cross-condition TOPSIS comparison in Table I because this simulation runs the proposed controller and lacks the other experimental conditions and their weights.

## Door passage

[CANINE](https://arxiv.org/pdf/2605.19501) describes a rigid attachment, an autonomous planner based on Xiao et al., and three subskills. See the task description on p. 3, system on p. 5 and study protocol on pp. 20–21. The PDF leaves the continuous controller settings and exact low-level transition guards unspecified. [Machine::update](src/door.cpp) implements a reconstruction. [Observation](src/door.hpp) separates its inputs from the simulated operator. The coaching, curriculum and feedback systems are outside this implementation.

| Phase | Policy and conditions |
|---|---|
| Navigate to door | A wall-side approach waypoint brings the person alongside the latch. The rigid-guide planner uses a single all-taut sequence for the entire horizon. The robot finishes its yaw adjustment in place at 45° toward the wall. Docking requires a position error no greater than 5 cm, heading error no greater than $10^{-7}$ rad and a lever within 0.73 m of the person. |
| Open door | The robot holds its position and yaw. It issues zero base commands and calls no motion planner. The person releases the guide, reaches for the lever, pulls the panel open, releases the lever and returns to the guide. |
| Enter room | After the handoff, the gate checks that the person holds the guide, has released the door lever and is ready. The panel must be at least 80° open with 0.80 m of projected free width and three unobstructed LiDAR rays through the aperture. Each condition must hold continuously for 0.24 s. The controller then solves from the measured regrasp pose, first aiming for the opening and then for the interior goal. Completion requires both disks beyond the far jamb and the pair at their target pose. |
| Stopped | Losing the guide during either robot-led leg, a detected hazard, or a closing or obstructed door during crossing stops motion. The opening and entry stages each have a 25 s timeout, adapted from the study's intervention rule. |

The approach begins below the latch and runs along the wall. The docking goal places the base on the latch side, outside the panel's sweep. The 45° setpoint is the robot's yaw. The rigid guide can pivot separately. With the guide held, the reconstructed endpoint from Eq. (1) gives the person's position. With the guide released, the same endpoint describes the free handle while the simulated person follows the door lever. A passive joint returns the guide toward the rear centerline at up to 1 rad/s. This return motion and the scripted handoff are simulation assumptions. Regrasp occurs where the person meets the free handle, with no jump in either body position.

The [four snapshots](output/experiments/door/handoff.png) show the handoff. In the recorded run, the base parks at 14.55 s with the lever 0.60 m from the person. The guide is released at 14.90 s. The person releases the door lever at 19.90 s and takes the guide back at 21.53 s. The first entry solve occurs at 21.78 s. At the simulated 40 Hz handoff rate, the 0.24 s stability check takes ten complete intervals.

The world includes a 1.20 m panel with a known hinge. The sensor casts 720 rays and intersects each one with the moving panel as well as static geometry. The planner uses the static map and a bounding box of the sensed panel pose. The simulation checks body clearance against the true segment with 2 cm padding and samples the rigid guide at 2 cm spacing, including when it is free. It also checks the separation of the person and the robot. The opening motion is a kinematic human input with a reach check. Door torque, contact dynamics, human intent recognition and hardware interlocks are outside the model. The 2D LiDAR and scripted operator support reproducible tests of the state machine.

See [tests/experiments.cpp](tests/experiments.cpp) for gait threshold, collision, motion, sensor and state transition tests. The tests include partial openings, a blocked aperture, an unreleased handle, reclosure, missing readiness, lost connection and timeouts.
