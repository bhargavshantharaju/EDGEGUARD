EDGEGUARD — Software-First Architecture & Implementation Plan
Revision 2 (Windows-native, Blender 5.1+), 7 Dec 2026 · Target event 28–29 Dec 2026 (about 3 weeks) · Status: design only. Nothing here has been built, run or measured.
Change log (revision 2)
#	Area	Change	Where
1	Platform	Windows 11 native is the primary environment (project root C:\Users\LENOVO\Desktop\Code_red). Linux assumption, MUJOCO_GL=egl/osmesa and POSIX-only tooling removed. WSL2 only if a concrete incompatibility is measured.	1, 5, 11
2	Rendering	New Renderer abstraction with classic OpenGL, Filament and state-only backends, chosen by a Windows probe in M0.	5
3	Blender	Blender 5.1 or newer (not 4.x LTS), subject to compatibility tests. Dev-time Blender MCP is separated from the runtime EDGEGUARD viewer add-on.	4, 11
4	Competition	Section 13 now separates known, reported-but-unverified and unknown. Hardware/sim acceptance is an explicit unresolved go/no-go item.	13
5	Gripper	Geometry-based aperture-to-hinge mapping replaces linear interpolation; tests for closed, intermediate, open; collision and grasp-contact verification.	3, 5
6	Blender sync	Coordinate, quaternion and mesh-local conventions defined; poses sent per visual geom; meshes exported from the compiled MuJoCo model; sync tests on known configurations.	4
7	World-model contract	Model predicts the next estimated state; privileged ground truth is labels and diagnostics only; analytic ablation uses estimated inputs only.	6, 9
8	Determinism	Bitwise reproducibility scoped to one platform/binary/config; tolerance tests elsewhere.	5
9	Milestone 0	Reordered: Windows, GPU, model load, RGB render, gripper mapping, grasp stability. No Blender polish before the M2 gate.	12
10	Risk register	Rewritten for Windows, Filament, Blender 5.1, MCP safety, contract leakage.	14
11	New tab	Ordered Claude Code implementation prompts with acceptance criteria and required tests.	Prompts tab
Everything numeric in this document is a design target or proposed threshold, not a result. Claude Code must report measured values and must not loosen a threshold silently.
0. Verified, reported and unverified
Verified from public sources
•	The SO-ARM100 repository ships MuJoCo MJCF models for the SO-101 (Simulation/SO101/: so101_new_calib.xml, so101_old_calib.xml, scene.xml, joints_properties.xml with STS3215 damping/friction/armature). LeRobot publishes SO-101 URDFs (Apache-2.0).
•	The SO-101 MJCF README notes that the gripper is an angular hinge in MuJoCo while LeRobot uses a linear 0–100 gripper value. The mapping is ours to build (section 3).
•	A separate SO-100 MJCF (v1.3, Apache-2.0, MuJoCo 3.1.6 or later) uses position actuators and impratio=10 with elliptic cones for better no-slip contact.
•	MuJoCo documentation describes the Filament renderer (mjrf) as recommended for new applications, with the classic OpenGL renderer in maintenance mode. Filament is an optional library; building MuJoCo from source needs a CMake option.
•	Blender Lab's MCP setup lists Blender 5.1 or newer as a requirement, plus the add-on, an MCP server and an LLM client. I could not open the official wiki page (the site blocks automated access) and confirmed this on blender.org's MCP page.
Reported in your review, not independently verified by me
•	Public CODERED'26 information describes the final round as an offline 24-hour product-development sprint that needs a functional prototype or MVP. My searches did not surface the official event page.
Unverified (Milestone 0 must measure)
•	Official PS-1 text and any hardware or physical-demo requirement.
•	Whether the installed MuJoCo Python package exposes the Filament renderer on Windows, and whether offscreen RGB works on your GPU.
•	Cube size vs. jaw opening, grasp stability with the stock collision geometry, and the true gripper aperture curve.
•	PyTorch CUDA support for the RTX 5060 on Windows, Blender's bundled Python version, and live viewer frame rate.
1. Executive architecture
Thesis: build a deterministic MuJoCo + Python system that runs natively on Windows and whose intelligence (perception, estimation, world model, CEM/MPC, safety, execution) touches the simulator only through a RobotInterface that a real SO-101 could also implement. Blender is a viewer, not a component of the system.
Layer	Decision	Main alternatives rejected	Why
OS / runtime	Windows 11 native, PowerShell scripts, uv lockfile	Linux, WSL2 as primary	It is your actual machine and the event laptop. WSL2 adds GPU/display indirection; keep it only as a fallback for a measured problem.
Physics	MuJoCo 3.x, CPU	Isaac Sim/Lab, ManiSkill3, PyBullet, MJX	Isaac needs far more VRAM headroom than 8 GB; MJX contact is weaker for grasping. MuJoCo CPU is fast and has the SO-101 model.
Perception camera	MuJoCo offscreen RGB behind a Renderer abstraction; backend chosen by an M0 Windows probe	Blender renders; hard-coded EGL/OSMesa	Blender renders are slow and add a domain gap. EGL/OSMesa are Linux settings.
Runtime viewer	EDGEGUARD Blender add-on (stdlib sockets) plus web dashboard	Blender only; MCP as runtime link	The viewer must work without MCP and without pip packages inside Blender. The dashboard is the evaluator's safety net.
Dev-time Blender	Official Blender Lab MCP (Blender 5.1+) to author scenes and materials	Hand-building every asset	Speeds up scene creation; never imported by the runtime.
World model	Object-centric, history-conditioned ensemble of probabilistic dynamics MLPs predicting the next estimated state	Dreamer/RSSM, JEPA, video prediction, transformer	Image world models need more data and compute than three weeks and 8 GB allow.
Planner	CEM-MPC with ensemble rollouts	MPPI, gradient MPC, RL policy	Simple, parallel, debuggable. MPPI is a drop-in variant.
Safety	Independent rule-based governor with its own kinematics	Learned safety critic	Must not share failure modes with the model.
Transport	Localhost UDP latest-wins frames to Blender; FastAPI WebSocket and REST for the dashboard	ZeroMQ inside Blender, gRPC, shared memory	Stdlib-only in Blender, lossy by design so viewers cannot stall the sim.
Challenges to the brief
1.	"World model beats a conventional controller" will probably be false in nominal conditions: a good IK pick-and-place on a deterministic sim is hard to beat. The honest claim is advantage under uncertainty (variable friction/mass, slippage, noisy perception, disturbances). Section 9 is built around that.
2.	IK does not disappear. A Cartesian-action interface still needs low-level IK. The distinction is that the planner's choices (approach, grasp yaw/height, closing, lift speed, regrasp-or-proceed) come from model predictions rather than fixed scripted waypoints.
3.	Image-based world model: not the core. If the panel expects a visual model, add an image-latent head as an ablation only after M5.
4.	Sim-only may not satisfy PS-1. The requirement is unverified; keep the hardware path alive through the interface design (section 13).
5.	Renderer choice is a data decision. Perception is developed on one rendering backend; switching later changes the image distribution, so decide in M0 and freeze.
2. System architecture
            ┌──────────────── Dashboard (React/Vite) ◄── WebSocket/REST ──┐
            │                                                               │
  Blender viewer ◄── UDP latest-wins (StateFrame, overlays, 30 Hz, drop-stale)      │
            ▲                                                               │
┌───────────┴───────────────────────── EDGEGUARD backend (Python) ──────────┴──┐
│  API/Orchestrator (FastAPI)  ── experiment runner ── logger/recorder          │
│                                                                               │
│  Camera RGB ─► Perception ─► State Estimator ─► Task Assigner (color→bin)     │
│                                    │                    │                     │
│                                    ▼                    ▼                     │
│                          World Model (ensemble) ◄─ CEM/MPC Planner           │
│                                                         │ proposed action     │
│                                                         ▼                     │
│                                      Safety Governor (independent) ─► veto/clip│
│                                                         │ approved action     │
│                                       Executor + failure monitors/recovery   │
└──────────────────────────────────────────┬────────────────────────────────────┘
                                            │ RobotInterface (the only seam)
                      ┌─────────────────────┴───────────────┐
                      │ MuJoCoSim (headless, authoritative)  │   future: LeRobot SO-101 driver
                      └──────────────────────────────────────┘
Rule of ground truth: the simulator exposes GroundTruth only to the recorder (labels), the evaluator (metrics) and tests. A lint/test greps and fails the build if perception, estimation, planner, safety or execution import it.
3. Robot platform selection
Option	Pros	Cons	Verdict
SO-101 (MJCF in SO-ARM100 repo)	Target platform; official MJCF and URDF; STS3215 motor properties; Apache-2.0; no purchase needed for sim	5 arm DoF plus gripper (no full 6-DoF IK; top-down grasps only); gripper is a hinge in the MJCF; contact tuning needed; small workspace	Primary
SO-100 5-DoF MJCF	Documented contact settings	Older design, different geometry	Reference for contact tuning
Franka Panda / UR5e + 2F-85 (MuJoCo Menagerie)	Very well-tuned grasping	Not the target hardware; breaks the sim-to-real story	Use only as the replaceability test (swap via config)
Decision: SO-101, new-calibration model, driven through a RobotSpec YAML (joint names, limits, actuator gains, EE site, gripper map reference, camera extrinsics, workspace box). The intelligence layer reads only RobotSpec. Acceptance test: replace the SO-101 with a second arm via config and pass the unit and integration suite with no code change in perception, planner or safety.
Gripper aperture mapping (geometry-based, not linear in hinge angle)
•	Normalised aperture a in [0, 1] is defined from measured jaw separation: a = (d - d_min) / (d_max - d_min), where d is the clear distance between the two jaw contact faces along the closing axis, computed from the compiled model. It is never derived by interpolating the hinge angle linearly.
•	tools/calibrate_gripper sweeps the hinge across its MJCF range (at least 64 samples), runs forward kinematics, measures d with mj_geomDistance between the designated pad geoms (or pad support points), and writes robots/so101/gripper_map.yaml with the sample table, the MJCF hash and the measured d_min, d_max.
•	Runtime uses a monotone interpolant (for example PCHIP) of the table and its inverse. The script fails if the curve is not monotone, and the loader fails if the MJCF hash no longer matches the map.
•	The script reports the maximum difference between the geometric a and a naive linear one, so the nonlinearity is a measured number, not an assumption.
•	The LeRobot 0–100 gripper convention is a separate, explicitly flagged conversion (100 * a). Treat it as unverified until it is calibrated against a real arm.
Gripper mapping tests (proposed tolerances; report measured values)
•	Closed: a = 0 gives the closed hinge angle and d within 0.5 mm of d_min.
•	Intermediate: a = 0.25, 0.5, 0.75 give measured d within 0.5 mm of the target d.
•	Fully open: a = 1 gives the upper hinge limit (within 1e-6 rad) and d = d_max.
•	Monotonicity, round trip a -> theta -> a within 1e-3, and stale-map detection after an MJCF edit.
Collision geometry and grasp-contact verification
•	Dump every jaw/pad geom with contype, conaffinity, group, size and friction; review them against the rendered collision view.
•	Scripted grasp of the cube: at least two contacts on opposite cube faces from the designated pad geoms, contact normals within a proposed 15 degrees of antiparallel, no jaw-to-table contact on a nominal approach.
•	Hold test: cube lifted and held 2 s with vertical drift below a proposed 2 mm; 20 of 20 seeded grasps hold at default friction.
•	Cube edge must fit the measured d_max with at least 8 mm margin; record both numbers.
M0 go/no-go checks: (a) model loads on Windows; (b) FK from the model matches the MJCF site pose to below 1e-6 m; (c) IK reaches at least 95% of sampled table points with a top-down gripper; (d) all gripper mapping and grasp tests above pass.
4. Blender digital twin and MuJoCo synchronisation
Principle: Blender displays; it never simulates, decides or holds authoritative state.
Two separate Blender roles
Role	Purpose	Runs when	Rules
Dev-time Blender MCP (official Blender Lab, Blender 5.1 or newer)	Lets Claude author the scene, materials, lighting and camera rigs inside Blender	Only while building assets	Its output is a committed .blend plus exported assets. Never imported by backend or viewer. It can execute Python inside Blender, so keep it off during demos and never in the evaluation session. Use a different local port from the viewer.
Runtime EDGEGUARD viewer add-on (viewers/blender/edgeguard_viewer)	Displays StateFrames, overlays and replays	During demos and replays	Stdlib-only networking, no pip packages inside Blender, no MCP dependency, no imports from simulation code. Works with the MCP add-on disabled.
Version: Blender 5.1 or newer, subject to compatibility testing. Record the exact version installed and Blender's bundled Python version (do not assume it matches the system Python). Configure the executable through EDGEGUARD_BLENDER_EXE.
Scene (.blend, Git LFS)
•	Robot: one Blender object per visual geom, created from meshes exported from the compiled MuJoCo model. No Blender armature or IK, since that would be a second kinematic model.
•	Workcell: tabletop with grid and axis gizmo, 3–4 coloured cubes, 3 colour-coded bins with ID markers, camera-frustum object matching the sim camera, workspace-box wireframe.
•	Overlay collections: detection boxes with confidence, estimated vs ground-truth ghost objects, planned trajectory polyline (best CEM candidate plus translucent top-k), predicted object positions at t+k, keep-out regions, safety-intervention flash, failure/recovery label.
•	Lighting and camera presets; EEVEE for live display, Cycles only for offline replay renders. Visual polish waits until the M2 gate.
Coordinate and transform conventions (single source: contracts/transforms)
•	World frame: MuJoCo and Blender are both right-handed, Z-up, metres. The world frame is used unchanged (no axis swap, unit scale 1.0).
•	Quaternions: MuJoCo xquat and Blender mathutils.Quaternion are both scalar-first (w, x, y, z). The wire format is (w, x, y, z). SciPy uses (x, y, z, w), so every conversion lives in one module with round-trip and double-cover (q and -q) tests.
•	Poses are sent per visual geom (geom_xpos, geom_xmat converted to a quaternion), not per body, so geom-local offsets are already applied.
•	Mesh-local frames: MuJoCo recentres mesh assets when it compiles a model, so file coordinates are not the compiled ones. tools/export_blender_assets therefore exports vertices and faces from the compiled model (with the MJCF mesh scale applied) and the Blender transform is the geom world pose. The sync test below decides whether this holds; do not hand-fix offsets.
•	Primitive geoms (box, cylinder, capsule, sphere): MuJoCo half-sizes to Blender dimensions are unit-tested.
•	Cameras: both look down their local -Z with +Y up; MuJoCo fovy is vertical field of view. A projection test (known 3D points through both cameras) must match within 1 pixel (proposed).
Sync protocol
•	The sim publishes a StateFrame at 30 Hz (decimated from physics) as one localhost UDP datagram: {schema_version, seq, sim_time, wall_time, geoms[{id, pos, quat}], objects[...], gripper_a, overlays{...}, events[last N with ids]}. Events are repeated in later frames and de-duplicated by id, so dropped datagrams lose nothing.
•	Blender add-on: modal timer (about 33 ms), non-blocking recv, keep only the newest frame, interpolate between the last two frames by sim_time.
•	Commands (start, pause, reset, scenario) go from the Blender panel to the backend REST API. Blender never writes to the simulator.
•	Timing isolation: the sim loop never waits on any viewer. Real-time factor is a config knob (as fast, 1x, 0.25x). A sequence-gap counter appears in diagnostics.
•	Replay: every episode is stored as a trajectory file plus overlay events; replay feeds the same viewer at any speed.
•	Fallback: if the add-on is unstable, ship the web dashboard with the MuJoCo passive viewer and use Blender only for pre-rendered replays.
Sync tests (must pass before any visual polish)
1.	Pure Python: transform and quaternion round trips, including seeded random poses.
2.	Headless Blender (blender --background --python tests/blender/test_sync.py): load the exported scene, apply StateFrames for known configurations (zero, mid-range, each joint at both limits, 5 seeded random poses, gripper at a = 0, 0.5, 1), then compare each geom matrix_world and the EE marker with MuJoCo geom_xpos/geom_xmat/site_xpos (proposed tolerance 1e-5 m and 1e-4 rad), plus transformed mesh vertices within a proposed 0.1 mm.
3.	Camera projection test (above).
4.	Replay determinism: the same trajectory file gives identical Blender transforms within tolerance.
5.	Isolation: kill the Blender process mid-run; the simulation must continue, and step-time statistics with and without a subscriber must stay within a proposed 5%.
5. MuJoCo simulation, rendering and reproducibility
Model and timing
•	Model composition: scene.xml is generated programmatically from RobotSpec and SceneConfig (robot include, table, bins with walls, N cube bodies with free joints, cameras, lights), so randomisation never edits XML by hand.
•	Timing: physics dt = 0.002 s (500 Hz) with joint position control every physics step; decision step 0.2 s (5 Hz), i.e. 100 physics steps; camera captured once per decision step at a configurable resolution (starting point 224x224).
•	Actuation: position actuators with gains/damping from joints_properties.xml; commands rate-limited in the executor, not in the model.
•	Contacts: elliptic cone, impratio near 10 (the documented SO-100 recipe), friction and solref/solimp tuned in M0 until the grasp tests in section 3 pass. Gripper pads may need the extra box geoms the SO-100 package used.
•	Gripper: the controller commands a hinge angle; everything above RobotInterface sees normalised aperture a, converted through gripper_map.yaml (section 3).
Rendering abstraction (Windows-native)
•	Renderer protocol: render_rgb(camera, width, height) -> uint8[H, W, 3], optional depth, info() (backend, version, GPU adapter), close(). Backends are selected by config:
1.	mujoco_gl: classic mujoco.Renderer using a native OpenGL context. On Windows do not set MUJOCO_GL=egl or osmesa; those are Linux options and must not appear in code or scripts.
2.	filament: MuJoCo's own documentation recommends the Filament renderer for new applications, but it is an optional library and its exposure through the installed Python package on Windows is unverified. M0 probes for it with a half-day time box. Do not build MuJoCo from source for it unless the probe shows a clear benefit. A third-party Filament wrapper exists on PyPI (mujofil); it is unvetted, so treat it as experimental only and never as a dependency.
3.	null: state-only runs for throughput experiments.
•	Selection is a data decision: the backend name and version are written into every dataset manifest, perception is evaluated only on the backend it was developed on, and a backend change means regenerating image data.
•	The classic backend needs an OpenGL context on an interactive desktop session. Launch batch jobs from a normal PowerShell session; running them as a service or scheduled task without a session is untested (M0 checks).
•	Render probe (M0): three cameras at 224x224; correct shape and dtype; non-constant image; a known cube's pixel region matches its expected colour class; throughput measured and reported (no target assumed); no handle or memory growth over 1,000 renders; two processes rendering in parallel.
Domain randomisation (per episode, seeded)
•	Cube position and yaw, colour assignment, mass range, friction range (including slip-prone values), bin jitter, lighting, camera pose jitter, camera noise and blur, and an optional mid-episode disturbance (bump an object, drop friction at grasp). Train and test ranges are disjoint where section 9 says so.
Reproducibility and determinism (scoped)
•	Seeding: one numpy.random.Generator per episode drives all randomness; MuJoCo state is reset from a keyframe; the config hash and an environment fingerprint (OS build, Python, MuJoCo, NumPy, PyTorch, CUDA, driver, GPU) are stored with every episode.
•	Level 1, bitwise: on the same machine, the same MuJoCo binary and Python environment, the same configuration, single-threaded physics and no rendering in the loop, two runs with one seed must give identical qpos trajectories (hash comparison over a fixed horizon). This claim is limited to that environment.
•	Level 2, tolerance: across machines, builds or thread counts, trajectories are compared with a tolerance (proposed 1e-6 on short horizons); once contacts make the system chaotic, compare outcomes statistically instead of step by step.
•	Rendering is not bitwise: compare images by mean absolute difference and compare perception results by agreement rate (proposed thresholds, measured in M1/M2).
•	Training: set all seeds and use deterministic algorithms where available; GPU runs are reproducible only within a tolerance (proposed: validation NLL within 2% across repeated runs), and the CPU path should be closer.
Headless batch on Windows
•	Headless means no visible window and no Blender. Use spawn multiprocessing (no fork), if __name__ == "__main__" guards, one simulator and one renderer per worker, and explicit shutdown messages instead of POSIX signals.
•	Keep .venv, datasets and run outputs out of a synced folder. If Desktop is redirected to OneDrive, file locking and sync storms can corrupt long runs, so point EDGEGUARD_DATA_DIR at an unsynced path. Keep paths short and use pathlib throughout.
Observations and transitions: Transition = (EstimatedState_t, action_t, EstimatedState_t+1, events, labels). Image-derived states come from the real perception and estimation pipeline; GroundTruthLabels are stored separately (section 6).
6. World model specification
What it predicts (decision): the next estimated state, meaning what the deployed estimator would report after the action, plus event probabilities. It does not predict privileged physical state. At deployment the planner only has estimates, so training and planning stay in one representation. The cost is that targets carry estimator noise, which the Gaussian variance models as aleatoric uncertainty, and that perception error caps accuracy. Both are measured separately (section 9).
Data contract (three types, never mixed)
•	EstimatedState (model input and target): measured proprioception (joint positions and velocities with the configured sensor-noise and quantisation model, aperture a from the gripper map), end-effector pose from forward kinematics of the measured joints, object slots (K = 6, masked) with estimated x, y, yaw, colour class, visible flag and held_est, plus static bin centres from calibration. History is the last 3 estimated states and actions. Estimator covariance is not part of the rollout state; at time t0 it is passed to the planner and safety layer as a separate perception_uncertainty scalar.
•	GroundTruthLabels (supervision and diagnostics only): true object poses, contact-based held, slip_event, collision_event, placed_in_correct_bin. They live in separate shards and a separate type. The model's forward signature accepts only EstimatedStateBatch; a test asserts this and a lint rule forbids importing the ground-truth module from perception, estimation, world_model, planner, safety and execution.
•	Prediction (model output): next EstimatedState mean and ensemble spread, plus event probabilities (held, slip, collision, placed_ok) and a visible probability per slot.
Supervised targets: the change in estimated proprioception and object slots between t and t+1 as produced by the real pipeline on rendered images (loss masked where visible is false in the target), and event labels derived from ground truth. Ground truth may label events but is never a model input.
Rollout representation: autoregressive in estimated-state space. Each step feeds the predicted estimated state (ensemble mean, or one member for risk-aware sampling) back as input and updates the history window with predictions. The planner's cost terms use only estimated quantities (for example estimated distance to a bin centre).
Data generation consequence: real targets require rendering and estimation for every training episode. Plan A is to render all episodes at moderate resolution. If throughput is too low, Plan B fits a perception-noise model (estimate minus ground-truth residuals per class and image region) on a rendered subset and uses it to synthesise estimated states for the rest. Plan B must be validated by training on synthetic estimates and testing on held-out real-pipeline episodes. The manifest flags every shard with estimates_source: pipeline | noise_model, and planner evaluation always runs the real pipeline.
Action: a = [dx, dy, dz, dyaw, g]: bounded Cartesian end-effector target delta plus a gripper aperture target in a units, held for one decision step (0.2 s). The executor converts this to joint targets with damped-least-squares IK and the gripper map.
Analytic-dynamics ablation (same contract): AnalyticDynamics implements the same DynamicsModel.rollout interface and receives only EstimatedState and actions. The end effector follows the commanded delta with a first-order lag; objects stay put unless the estimated state says the object is held (aperture below a threshold and the object inside the end-effector gate), in which case they move with the end effector; event probabilities are fixed constants. Its few parameters are set in config or fitted on the estimated training split with the same code path as the learned model. It never sees ground truth, and the lint rule and type check apply to it exactly as to the learned model.
Architecture (target ~1–3 M parameters per member):
•	Per-object encoder (shared MLP) + EE/proprio encoder → permutation-invariant pooling (masked attention or DeepSets) → 3×256 MLP trunk conditioned on action and history.
•	Ensemble of M = 5 independently initialised members, bootstrapped data subsets.
•	Heads: Δproprio and Δobject pose (Gaussian mean + clamped log-variance); held/grasp-success logit; slip_event logit; collision_event logit; placed_in_correct_bin logit at release.
Losses: Gaussian NLL (+ small MSE term for stability) on deltas; BCE with class weighting on event heads; multi-step rollout loss over k ≤ 8 steps with a teacher-forcing → free-running curriculum; weight decay and ensemble diversity via different seeds/data bootstraps. Failures are a minority class, so the dataset policy deliberately oversamples them (§9).
Training: AdamW, cosine schedule, mixed precision on the RTX 5060, early stopping on rollout NLL. Needs a PyTorch build with CUDA 12.8+ for Blackwell cards. This is a known requirement for RTX 50-series, but check it with torch.cuda.get_device_capability() before relying on it. Training a model this size should be minutes-to-an-hour on GPU and feasible on CPU; the CPU path is the same code with device=cpu and a smaller ensemble (M=3) if planning latency requires.
Checkpoints: models/<run_id>/{ckpt.pt, config.yaml, dataset_hash, metrics.json, normalisers.json}; the loader refuses a checkpoint whose dataset schema version mismatches.
Inference interface (shared by the learned model and the analytic ablation):
DynamicsModel.rollout(state0: EstimatedState, history, action_seqs[B, H, 5]) -> Prediction{
  mean_states[B, H+1, ...], std_states[...],      # ensemble mean / disagreement, estimated-state space
  event_probs{held, slip, collision, placed_ok}[B, H],
  visible_probs[B, H, K],
  member_outputs (optional, for CVaR)
}
Why not the alternatives: RSSM/Dreamer-style latent models and image-space prediction need much more data and tuning and are the riskiest choice for a 3-week budget; a recurrent model adds training instability for little gain over a short history window; a single deterministic model gives no uncertainty signal for the safety layer. Honest limitation: predicting from estimated state means perception errors propagate into predictions; we measure that explicitly.
7. CEM/MPC planning specification
•	Task assignment (deterministic, not learned): from estimated state, choose the next object and its bin (colour → bin map). The planner optimises how to achieve the current phase: reach/hover, descend, grasp, lift, transport, release, retreat. Phase is tracked by the executor.
•	Candidates: N = 256–512 action sequences, horizon H = 10–15 steps (2–3 s), parameterised as per-step 5-D actions with smoothness prior.
•	CEM loop: Gaussian over action sequences; K = 4–6 iterations; elite fraction 10%; warm-start by shifting the previous solution; clip to action bounds; restarts with wider variance after a surprise.
•	Rollouts: all candidates × all ensemble members in one batched call.
•	Cost: J = w₁·‖EE − phase_target‖ + w₂·‖object − bin_target‖ (post-release) + w₃·P(slip) + w₄·P(collision) + w₅·ensemble_disagreement + w₆·‖Δa‖² + w₇·(1 − P(placed_ok)) at terminal. Aggregation across members is risk-averse (mean + λ·std, or CVaR over worst members).
•	Ranking and execution: pick the lowest-cost sequence; send only its first action to the safety governor; re-plan next step (receding horizon).
•	Replan triggers: every step by default, plus forced widening of the CEM distribution when the monitor detects a surprise (prediction residual above a calibrated threshold) or a failure event.
•	What the model contributes beyond IK: choice of grasp yaw and approach height, closing timing, lift acceleration, and whether to regrasp, all selected by predicted slip/hold probabilities rather than fixed constants.
•	Latency budget: planning ≤ 100 ms per step on GPU, ≤ 200 ms on CPU (otherwise cut N, K or M). These are targets; measure in M4.
Planner interface (consistent with section 6): the planner receives an EstimatedState and history, calls DynamicsModel.rollout (learned or analytic), and scores candidates with cost terms defined on estimated quantities only. It never reads ground truth. The safety governor does not consume model predictions as authority (section 8).
8. Safety governor and recovery
Independence: separate module and process-safe design; loads its own FK/limits from RobotSpec; imports nothing from world_model or planner. Deterministic and unit-testable.
Checks on every command (decision rate) and every control tick (limits):
1.	Joint limits with margin; 2. joint velocity, acceleration, jerk; 3. EE workspace box and table height floor; 4. swept-volume collision check (capsule links vs. table, bins, non-target objects) using estimated state plus inflation margin; 5. grasp preconditions: gripper above object within tolerance, estimator confidence above threshold, object not already in a bin, approach direction valid; 6. release preconditions: EE over the intended bin; 7. uncertainty gate: ensemble disagreement or event-probability spread above threshold → degrade (slow down, re-observe, choose a conservative approach); 8. watchdogs: perception staleness, planner timeout, link loss.
Outcomes: APPROVE, CLIP (project onto the safe set and flag), VETO (substitute hold/retreat), ESTOP (latched until operator reset). Every non-APPROVE verdict is logged with the violated rule and shown in the UI.
Failure monitors (deterministic rules, clearly not learned): grasp failure (gripper closed beyond aperture threshold / no object lift), slip (object pose diverges from EE during carry), drop, collision, misplacement (final position outside correct bin), perception loss. Recovery: re-observe → re-plan with updated state → retreat to a safe pose → retry up to N → mark object skipped and continue. All thresholds live in config.
Tests: property-based fuzzing (Hypothesis) with adversarial action streams → zero limit violations leave the governor; scripted fault injection (stale perception, NaN actions, planner timeout); mutation test (disable one rule → at least one test fails).
9. Dataset, experiments and evaluation
Data policy (three sources, mixed):
1.	Scripted IK teacher with injected noise and randomised grasp parameters → plenty of successes and natural failures.
2.	Random/perturbed exploration around grasp and release → rare-event coverage (slips, drops).
3.	On-policy rounds: run the current planner, collect, retrain (2–3 rounds).
Targets: ~30–50 k transitions for round 1 (design target), failure transitions ≥ 25%. Per-episode metadata: seed, config hash, object properties, outcome labels. Format: Parquet/NPZ shards + manifest.json (schema version, counts, hash). Optional export adapter to LeRobot dataset format to keep the hardware path open.
Splits (by episode seed, never by transition): train / val / test-in-distribution / test-OOD where OOD varies one factor at a time: (a) object positions in an unseen table region, (b) unseen friction range, (c) unseen mass range, (d) more objects than training, (e) camera pose jitter beyond training range.
Evaluation suites (same seeds across methods, paired): Nominal · Perturbed (friction/mass/pose-noise ranges) · Disturbance (bump or friction drop at grasp) · OOD (a–e above).
Methods compared (all get the same camera/perception/estimator, same safety governor, same action interface):
•	A. IK baseline: scripted waypoints from estimated object pose, open-loop pick/place.
•	A+. IK + retry: A with the same failure monitors and fixed retry logic (the fair baseline).
•	B. EDGEGUARD: ensemble world model + CEM-MPC.
•	Ablations: B without ensemble (single model); B without uncertainty cost; B without history input; B without safety governor (sim-only, to show its value); B without replan-on-surprise; same CEM with a non-learned analytic dynamics model (estimated-state inputs only, no privileged data; isolates the value of learning); untrained/shuffled-weights model as a sanity check.
Metrics: task success (all objects in the correct bin), per-object placement accuracy, completion time (sim seconds), attempts per object, recovery rate (failure events followed by eventual success ÷ failure events), safety violations per episode (limit and ground-truth contact violations), prediction error (against the estimator's next state, which is the training target, and against ground truth as a diagnostic only; object-pose MAE at horizons 1/5/10; event AUROC/Brier; calibration of ensemble variance), planner latency, CPU/GPU use.
Statistics: ≥ 200 paired episodes per method per suite (design target; scale to compute), Wilson intervals for rates, paired bootstrap for differences, report all suites including ones where B loses.
What would count as convincing (proposed, pre-registered before running):
•	B beats A+ on Perturbed and Disturbance suites by ≥ 10 percentage points absolute success, with the 95% paired CI excluding zero; and not worse than A+ on Nominal by more than 2 points.
•	The analytic-dynamics ablation loses a meaningful share of that gain (otherwise "learning" is not what helped).
•	Held-out prediction error rises gracefully on OOD, and ensemble disagreement correlates with actual error (rank correlation reported), so the uncertainty penalty is justified.
•	Zero safety-governor escapes in fuzzing; planning latency within budget.
If these are not met, report that plainly. All results are simulation metrics and must be labelled as such; none is physical validation.
10. Repository structure
Code_red/                       # C:\Users\LENOVO\Desktop\Code_red (existing files are never deleted)
  edgeguard/
    pyproject.toml  uv.lock  README.md  CLAUDE.md
    configs/            # yaml: robot, scene, sim, render, perception, model, planner, safety, experiments
    robots/so101/       # vendored MJCF/URDF/meshes, RobotSpec.yaml, gripper_map.yaml, licence notes
    src/edgeguard/
      contracts/        # EstimatedState, GroundTruthLabels, Action, Prediction, SafetyVerdict, Transition, EpisodeRecord, transforms
      sim/              # scene builder, MuJoCoSim, RobotInterface, randomisation, ground_truth (restricted)
      render/           # Renderer protocol; mujoco_gl, filament (optional), null backends; probe
      perception/       # OpenCV detector, camera calibration, bin/marker ID
      estimation/       # per-object filter, association, occlusion and held handling
      dataset/          # recorder, shards, manifest, splits, noise model, LeRobot export
      world_model/      # learned ensemble, AnalyticDynamics, losses, train, checkpoint, inference
      planner/          # CEM, cost terms, task assigner, IK and IK+retry baselines
      safety/           # governor, rules, kinematics, e-stop
      execution/        # IK controller, phase tracker, failure monitors, recovery
      eval/             # protocols, metrics, statistics, report generator
      api/              # FastAPI app, WebSocket streams, UDP frame publisher
    viewers/blender/    # edgeguard_viewer add-on, scene.blend (Git LFS), sync tests
    dev/blender_mcp/    # DEV-ONLY notes and config for Blender Lab MCP; not in the runtime lockfile
    tools/              # calibrate_gripper, export_blender_assets, probe_render, env_fingerprint
    frontend/           # existing dashboard, adapted
    scripts/            # setup.ps1, run_backend.ps1, run_sim.ps1, run_viewer.ps1, run_frontend.ps1, run_experiments.ps1
    tests/              # unit, integration, determinism, blender (headless), fuzz
    docs/               # architecture, contracts, protocol, install, reports/M0_report.md ...
Interfaces (contract-first): each stage consumes/produces only types from contracts/. Components are pure functions or small classes with explicit reset(seed); no module reads the simulator directly except through RobotInterface. Contracts are versioned (schema_version) and validated at module boundaries.
11. Technology stack and hardware (Windows 11 native)
Item	Recommendation	Note
OS and shell	Windows 11, PowerShell scripts, Git for Windows	WSL2 only if a concrete incompatibility is measured and logged
Python	3.11 or 3.12, chosen after checking MuJoCo and PyTorch wheels; uv with a lockfile	Blender has its own bundled Python; do not assume it matches
MuJoCo	3.1.6 or later; pin the exact version after M0	Required by the SO-100 MJCF; verify the SO-101 loads
Rendering	Classic mujoco.Renderer by default; Filament probed in M0	No MUJOCO_GL settings on Windows
PyTorch	A CUDA 12.8 or later Windows build for RTX 50-series	Verify the 5060 is recognised, run a real training step, keep the CPU wheel as fallback
GPU driver	Current NVIDIA driver; record the version	Part of the environment fingerprint
NumPy, SciPy, OpenCV	Pin after install; opencv-python-headless for the backend	
Backend	FastAPI, Uvicorn, websockets	
Blender	5.1 or newer; record exact version and bundled Python	Compatibility-tested in M0 (starts headless) and M6 (viewer)
Blender Lab MCP	Dev-time only; install per the official Blender Lab instructions (Blender 5.1+, add-on, separate MCP server, an LLM client; a third-party guide also lists Git and uv)	Never part of the runtime lockfile or the demo
Viewer transport	Python standard-library UDP	No pip packages inside Blender
Frontend	Existing React/Vite, Node LTS pinned	
Tooling	pytest, hypothesis, ruff, mypy, pre-commit, Git LFS	
Rule: pin only versions you have installed and tested; commit the lockfile after M0 rather than trusting numbers in a document.
Hardware: the RTX 5060 8 GB and 32 GB RAM are enough for the small world model. The CPU path keeps everything runnable without the GPU. No purchases are required for the software-first path.
Offline readiness: if the final round is offline (reported, unverified), assume no reliable internet at the venue. Build an offline bundle early: wheel cache, Blender installer, node_modules or built frontend, vendored robot assets, model checkpoints and datasets.
12. Roadmap (about 3 weeks; team of four)
Suggested ownership: A sim, robot and safety. B perception and estimation. C world model, planner and evaluation. D dashboard first; Blender only after the M2 gate. Each milestone ends with its tests passing and a written report with measured numbers; the next one does not start until then. All numbers below are proposed targets until measured.
#	Window	Objective and components	Acceptance criteria	Main risk
M0	8–9 Dec	In this order: (1) Windows environment, lockfile, GPU PyTorch test; (2) SO-101 MJCF loads, FK and RobotSpec; (3) RGB render probe with the Renderer abstraction, Filament time-boxed; (4) geometry-based gripper map; (5) collision and grasp-contact verification and stability; (6) Blender 5.1+ starts headless and its versions are recorded. No scene authoring	Report docs/reports/M0_report.md with measured values; render probe passes; gripper tests pass; 20 of 20 seeded grasps hold; FK error below 1e-6 m; IK reach at least 95%	Gripper contact instability; renderer unavailable on the GPU
M1	9–11 Dec	Headless robot controlled from Python: MuJoCoSim, RobotInterface, IK controller, seeds, environment fingerprint	Level-1 determinism test passes; tolerance test passes; 1,000-step headless run clean	IK limits of a 5-DoF arm
M2	11–13 Dec	Camera, perception, estimator, calibration, ground-truth separation lint	Detection and bin ID on validation seeds with position error reported in mm; no ground-truth import in the pipeline (lint passes)	Colour confusion under lighting randomisation
M3	13–15 Dec	Recorder, contracts, scripted-teacher data, baselines A and A+, batch runner, estimates_source flags, noise model if needed	500 episodes run without manual steps; manifest and splits; baseline metrics produced; PS-1 go/no-go item G1 resolved or consciously defaulted	Too few failure samples; unresolved G1
M4	15–19 Dec	World model, analytic dynamics, CEM-MPC, safety governor, monitors and recovery	Held-out prediction metrics logged; planner latency measured against budget; governor fuzz-clean; end-to-end episode with the learned model works	Model too inaccurate for contact events
M5	19–22 Dec	Full ablation protocol, OOD suites, report generator	Paired results with confidence intervals for every method and suite	Compute time, so reduce N
M6	20–24 Dec	Dashboard overlays; after the M2 gate, Blender viewer: conventions, sync tests, then visual work; replay	All sync tests pass before polish; viewer at 30 fps or better measured; sim timing unaffected by viewer	Blender 5.x instability, so fall back to the dashboard
M7	25–27 Dec	Freeze, offline bundle, rehearsal, one-click launch; hardware adapter stub only if G1 requires it	Cold start on a clean checkout under 10 minutes; 3 rehearsals	Late regressions
Final demonstration gate: one autonomous multi-object sort using camera, perception, estimator, world-model CEM, governor, physics and outcome verification, logged with predictions vs. actual outcomes.
13. Competition strategy and compliance
Known (from you): the event runs 28–29 Dec 2026, and the problem is PS-1, World Model Based Robotic Sorting.
Reported, not independently verified: public CODERED'26 information describes the final round as an offline 24-hour product-development sprint that requires a functional prototype or MVP. I could not find the official event page to confirm this.
Unresolved go/no-go items (do not assume either answer)
1.	G1: does PS-1 require a physical robot or a physical demonstration, or is a simulation-based prototype acceptable? Nothing here asserts that hardware is mandatory, and nothing asserts that a simulation-only submission is accepted.
2.	G2: is pre-built code, data or a pre-trained model allowed, or must development happen inside the 24 hours?
3.	G3: is the SO-101 required, allowed or approved as the platform?
4.	G4: scoring criteria (success rate, speed, safety, world-model use, a rubric) and any minimum episode or dataset requirement.
5.	G5: what must be submitted (code, video, report, live demo), and what hardware, if any, the organisers supply.
How to proceed under uncertainty
•	Build for the stricter case. The simulator is the development and evaluation harness, and the hardware path stays alive through RobotInterface, RobotSpec, shared joint names and a LeRobot-format export. A real-arm adapter is built only if G1 requires it, and it is tested against a mock.
•	Resolve or consciously default G1 before M3 exits (15 Dec). Any hardware purchase with a multi-week lead time has to be decided in the first days, before G1 is answered, so treat that as a separate risk decision.
•	If the final round is an offline sprint, everything must run on the event laptop without internet: build the offline bundle early and make the cold start scripted.
•	Never present simulation results as hardware validation.
Differentiators worth the effort: the paired ablation with the analytic-dynamics control; ensemble-disagreement-aware safety; prediction-vs-actual overlays in the live view; deterministic replay of any episode; a failure-injection button.
Skip: photoreal rendering for its own sake, an image-based world model as the core, RL training, multi-robot work, large LLM or VLM planning layers, and any dashboard page that is mostly text.
Demo script (5–7 min): start in Autonomous mode, show the camera feed with detections, show the planner's top-k trajectories and predicted outcome, let the robot execute, show prediction vs. actual, let the evaluator lower friction so predicted slip risk rises and the planner changes its grasp or regrasps, force an unsafe manual command to show the safety veto, then show the ablation table.
14. Risk register (revision 2)
ID	Risk	Likelihood	Impact	Mitigation and gate
R1	PS-1 does not accept simulation, or requires hardware (G1)	Unknown	Very high	Resolve or default G1 by M3 exit; keep the hardware adapter path; decide any long-lead purchase early
R2	MuJoCo RGB rendering fails or is slow on native Windows	Medium	High	M0 render probe; classic backend first; software-session limits documented; WSL2 only if a concrete issue is measured
R3	Filament renderer not exposed in the installed Python package	Medium	Low	Time-boxed probe; classic renderer is the default; no source build without a clear benefit; unvetted third-party wrapper is experimental only
R4	Renderer backend changes after perception work starts	Medium	High	Freeze the backend after M0; backend name in every manifest; regenerate images if it changes
R5	Gripper hinge-to-aperture map is wrong or nonlinear in ways not modelled	Medium	High	Geometry-based map, closed/intermediate/open tests, stale-map hash check
R6	Gripper contact unstable with the stock MJCF	High	High	M0 tuning of pads, friction, impratio; cube sized to jaw; 20-of-20 hold gate
R7	Blender and MuJoCo poses disagree (conventions, mesh recentring, quaternion order)	Medium	High	Conventions in one module; assets exported from the compiled model; headless Blender sync tests before polish
R8	Blender 5.1+ add-on instability or API differences	Medium	Medium	Compatibility test in M0 and M6; drop-stale transport; dashboard fallback
R9	Dev-time Blender MCP executes code in Blender during a demo or evaluation	Low	High	MCP is dev-only, off during demos, separate port, never in the runtime lockfile
R10	Ground truth leaks into perception, estimation, model or planner	Medium	High	Separate types, forward accepts only estimated batches, import lint, ablation uses the same contract
R11	Training targets need real rendering, so data generation is slow	Medium	Medium	Plan B noise model, validated on held-out real-pipeline episodes; estimates_source flag
R12	World model not better than IK in nominal conditions	High	Medium	Frame claims around perturbed and disturbed suites; report nominal honestly
R13	Too few failure samples to learn slip	Medium	High	Deliberate failure-seeking data; on-policy rounds
R14	Determinism claim overreaches (cross-machine, GPU training)	Medium	Medium	Bitwise only on one environment; tolerance tests elsewhere; environment fingerprint
R15	PyTorch CUDA build issues on the RTX 5060 under Windows	Medium	Medium	M0 GPU training step; CPU fallback; pin the working wheel
R16	OneDrive-synced Desktop corrupts or stalls long runs	Medium	Medium	Data and .venv outside synced folders via EDGEGUARD_DATA_DIR; short paths
R17	Windows multiprocessing and shutdown bugs in batch runs	Medium	Medium	spawn, explicit shutdown messages, process-lifecycle tests
R18	Planner too slow on CPU	Medium	Medium	Smaller N, K, M; GPU path; measured latency budget
R19	No internet at an offline venue breaks setup	Medium	High	Offline bundle and scripted cold start rehearsed in M7
R20	Scope creep over about 3 weeks	High	High	Milestone gates; M6 is cuttable; freeze on 25 Dec
15. Final recommended architecture and reasons
1.	MuJoCo CPU on native Windows, deterministic within a stated environment, is the physics authority; WSL2 is a measured fallback only.
2.	SO-101 behind a RobotSpec, with a geometry-based gripper map, keeps it the target platform and replaceable.
3.	Perception from MuJoCo offscreen RGB behind a Renderer abstraction, with the backend chosen and frozen after the M0 Windows probe; classical CV first. Estimation is separate from ground truth, enforced by types and tests.
4.	The world model predicts the next estimated state with event heads supervised by ground-truth labels; an object-centric, history-conditioned ensemble that fits 8 GB or CPU and provides uncertainty.
5.	CEM-MPC over Cartesian actions with risk-averse ensemble rollouts; IK is only the low-level actuator. The analytic-dynamics ablation uses the same estimated inputs.
6.	An independent rule-based safety governor that never trusts the model.
7.	Blender 5.1+ as a replaceable viewer fed by a lossy stdlib transport and checked by sync tests, plus a web dashboard as the primary evaluator view. Blender MCP is a dev-time authoring tool only.
8.	A paired, pre-registered evaluation with honest reporting; simulation results are never presented as physical validation.
9.	Resolve the PS-1 go/no-go items (G1–G5) before M3 exits, and prioritise Milestone 0 on Windows, GPU, model load, rendering, gripper mapping and grasp stability.






























Claude Code implementation prompts
Run these in order from C:\Users\LENOVO\Desktop\Code_red in Claude Code. Each prompt ends at a gate: do not paste the next one until every acceptance item has a measured result and the tests pass. Paste the gate report back to me if you want a review before moving on. Thresholds are proposed targets; if one fails, Claude Code must report it, not loosen it.
#	Milestone	Focus
P0	M0a	Audit, Windows environment, GPU smoke test, skeleton, CLAUDE.md
P1	M0b	SO-101 model, FK check, render abstraction and probe
P2	M0c	Gripper map, collision and grasp verification, M0 report
P3	M1	Headless sim, RobotInterface, IK controller, determinism
P4	M2	Perception, estimator, ground-truth separation
P5	M3	Recorder, dataset, baselines, batch runner
P6	M4a	World model, analytic dynamics, CEM planner
P7	M4b	Safety governor, recovery, end-to-end episode
P8	M5	Evaluation protocol and ablations
P9	M6a	API and dashboard
P10	M6b	Blender viewer and sync tests
P11	M7	Freeze, offline bundle, rehearsal
P0: Audit, environment and standing rules (M0a)
ROLE: Senior robotics/ML engineer on EDGEGUARD (CodeRed 2026 PS-1, software-first MuJoCo digital twin).

CONTEXT
- Working directory: C:\Users\LENOVO\Desktop\Code_red. Windows 11, native PowerShell. Do not assume Linux. Never set MUJOCO_GL=egl or osmesa, and avoid POSIX-only tools and signals.
- The design is the document "EDGEGUARD - Software-First Architecture & Implementation Plan" (revision 2). If reality disagrees with it, STOP and report; do not silently change the design.
- Never invent results. Every number in the plan is a proposed target. Record measured values with raw logs. If a target fails, report it; do not loosen it.

TASKS
1. Audit the folder: tree to depth 3, git status/branch/remote if a repo exists, any existing EDGEGUARD code or frontend, Python and Node versions, nvidia-smi output, and whether Desktop is OneDrive-redirected. Write docs/reports/M0_audit.md. Do NOT delete, move or overwrite any pre-existing file. Create all new work under Code_red\edgeguard\ on a new git branch edgeguard-sim.
2. Bootstrap a uv project (Python 3.11 or 3.12; state why). Install and pin: mujoco, numpy, scipy, opencv-python-headless, torch (a CUDA 12.8+ Windows build for the RTX 5060, with the CPU wheel documented as fallback), fastapi, uvicorn, websockets, pytest, hypothesis, ruff, mypy. Commit the lockfile.
3. Create the repository skeleton from plan section 10 (empty packages with __init__), scripts/setup.ps1, and tools/env_fingerprint.py that writes JSON: OS build, Python, package versions, CUDA, driver, GPU, git commit.
4. Write CLAUDE.md containing these standing rules: Windows native and pathlib; Renderer abstraction only; ground truth never imported by perception, estimation, world_model, planner, safety or execution; no invented results; thresholds are proposals; bitwise determinism claimed only for one fixed environment; Blender is a viewer, Blender MCP is dev-only; never present simulation as physical validation; PS-1 items G1-G5 are unresolved and must not be assumed; each milestone ends with passing tests, a report in docs/reports, and a git tag mN-pass; never delete pre-existing files.
5. If Desktop is OneDrive-redirected, set EDGEGUARD_DATA_DIR to an unsynced path and document it.

ACCEPTANCE (report measured values)
- A clean uv sync succeeds and `uv run pytest -q` passes.
- env_fingerprint.json is produced.
- torch.cuda.is_available() is True with the device capability printed, or the report states exactly why not.
- Audit report exists; git shows no modified or deleted pre-existing files.
- CLAUDE.md exists.

REQUIRED TESTS
- tests/test_env_cpu.py: tiny MLP trains 50 steps on CPU.
- tests/test_env_gpu.py: same on CUDA; skipped with an explicit reason only if CUDA is unavailable.
- tests/test_repo_lint.py: import-boundary lint asserting the six intelligence packages never import edgeguard.sim.ground_truth.

GATE: stop after printing a table of acceptance results. Do not start P1.
P1: SO-101 model, FK check and rendering (M0b)
CONTEXT: read CLAUDE.md and the plan sections 3 and 5. P0 must be tagged m0a-pass.

TASKS
1. Vendor the SO-101 MJCF (new-calibration variant) from the official SO-ARM100 repository into robots/so101/ with its licence file and the source commit hash noted. Write RobotSpec.yaml: joint names and limits read from the MJCF, actuators, EE site, gripper map reference (placeholder until P2), workspace box, camera extrinsics.
2. Implement a minimal scene builder (table, one cube, one bin, one overhead camera) generated from RobotSpec and SceneConfig.
3. Implement src/edgeguard/render/: a Renderer protocol (render_rgb, optional depth, info, close), a mujoco_gl backend using the classic mujoco.Renderer with a native Windows OpenGL context, and a null backend. Write tools/probe_render.py that also probes whether the installed mujoco package exposes the Filament renderer on Windows. Time-box the Filament attempt to half a day. Do not build MuJoCo from source and do not add the third-party mujofil package as a dependency; record the outcome.
4. Implement independent numpy forward kinematics from RobotSpec.

ACCEPTANCE (proposed; report measured values)
- The model loads on Windows with no warnings you cannot explain.
- Numpy FK matches MuJoCo site_xpos within 1e-6 m over 100 seeded random configurations.
- Render probe: three cameras at 224x224 return uint8 [H,W,3]; images are non-constant; the pixel region of a known cube matches its expected colour class; throughput is measured and reported; no handle or memory growth over 1,000 renders; two processes can render in parallel.
- docs/reports/render_probe.json records backend name, versions, GPU adapter and the Filament outcome.

REQUIRED TESTS: tests/sim/test_model_load.py, tests/sim/test_fk.py, tests/render/test_probe.py, tests/test_no_linux_render_env.py (fails if the repo sets or documents MUJOCO_GL=egl or osmesa).

GATE: all tests pass; write docs/reports/M0b_report.md; tag m0b-pass; stop. Do not start P2.
P2: Gripper mapping, grasp stability and M0 report (M0c)
CONTEXT: read CLAUDE.md and plan section 3. P1 must be tagged m0b-pass.

TASKS
1. tools/calibrate_gripper.py: sweep the gripper hinge over its MJCF range (at least 64 samples), measure clear jaw separation d between the designated pad geoms with mj_geomDistance (or pad support points), and write robots/so101/gripper_map.yaml containing the sample table, the MJCF hash, d_min and d_max. Do NOT interpolate the hinge angle linearly. Report the maximum difference between the geometric aperture and a naive linear one.
2. A Gripper class: normalised aperture a in [0,1] to hinge angle and back using a monotone interpolant (for example PCHIP). The loader must fail if the map is not monotone or the MJCF hash does not match.
3. Dump every jaw and pad geom (contype, conaffinity, group, size, friction) to docs/reports/collision_geoms.csv and save collision-view renders.
4. Scripted top-down grasp harness. Cube edge must fit d_max with at least 8 mm margin; record both numbers. Tune friction, solref/solimp, impratio and pad geoms, logging each change and its measured effect.
5. Reachability: IK reach test over a table grid with a top-down gripper.
6. Confirm `blender --background --version` runs for Blender 5.1 or newer; record the exact version and Blender's bundled Python version. Path comes from EDGEGUARD_BLENDER_EXE. No scene work.

ACCEPTANCE (proposed; report measured values)
- Closed: a=0 gives d within 0.5 mm of d_min. Intermediate: a=0.25, 0.5, 0.75 give d within 0.5 mm of target. Open: a=1 gives the upper hinge limit within 1e-6 rad and d=d_max. Round trip a-theta-a within 1e-3. Stale-map detection works.
- 20 of 20 seeded grasps hold the cube for 2 s with vertical drift below 2 mm.
- At least two pad-to-cube contacts on opposite faces with normals within 15 degrees of antiparallel; no jaw-to-table contact on a nominal approach.
- IK reaches at least 95% of the sampled table points.
- docs/reports/M0_report.md has a go/no-go table with every measured value and any failure stated plainly.

REQUIRED TESTS: tests/gripper/test_map.py (closed, intermediate, open, monotone, round trip, stale hash), tests/gripper/test_grasp_contacts.py, tests/gripper/test_hold.py, tests/sim/test_reach.py.

GATE: if 20/20 holds cannot be reached, STOP and propose options (cube size, pad geoms, friction) instead of proceeding. Otherwise tag m0-pass and stop.
P3: Headless sim, RobotInterface, IK and determinism (M1)
CONTEXT: read CLAUDE.md and plan sections 2, 5 and 6. M0 must be tagged m0-pass.

TASKS
1. contracts/: EstimatedState, GroundTruthLabels, Action, Prediction, SafetyVerdict, Transition, EpisodeRecord (all with schema_version) and contracts/transforms.py holding every quaternion/pose conversion (wire order w,x,y,z).
2. sim/: RobotInterface protocol (the only seam to the robot), MuJoCoSim implementation, sim/ground_truth.py (restricted access), seeded randomisation, decision step 0.2 s with 100 physics steps of 0.002 s.
3. execution/: damped-least-squares IK controller turning the Cartesian action [dx,dy,dz,dyaw,g] into joint targets with joint, velocity and acceleration limits.
4. CLI: `uv run python -m edgeguard.sim.run_episode --seed N --render none|mujoco_gl` running one headless episode and logging the environment fingerprint.
5. Measured proprioception: joint encoder noise and quantisation configured in YAML (no assumed values; defaults are documented placeholders).

ACCEPTANCE (proposed; report measured values)
- Level-1 determinism: two runs of the same seed in the same environment, single-threaded, no rendering, give identical qpos hashes over 5 s of simulated time.
- Tolerance test: changing thread count or process gives max |dq| below 1e-6 on a short horizon; the report states how it behaves over longer horizons.
- A 1,000-step headless run completes without error or NaN.
- Random reach test of the controller reaches at least 95% of targets within tolerance.
- Transform round trips (including q and -q) pass on 1,000 seeded poses.

REQUIRED TESTS: tests/determinism/test_bitwise_same_env.py, tests/determinism/test_tolerance.py, tests/contracts/test_transforms.py, tests/execution/test_ik_limits.py (never exceeds limits under random targets), updated import-boundary lint.

GATE: tests pass; write docs/reports/M1_report.md; tag m1-pass; stop.
P4: Perception, estimator and ground-truth separation (M2)
CONTEXT: read CLAUDE.md and plan sections 5 and 6. M1 must be tagged m1-pass.

TASKS
1. perception/: OpenCV colour-based object detector plus bin identification (colour and marker), camera calibration from the sim camera parameters, and pixel-to-table-plane position estimation. Perception receives rendered RGB only.
2. estimation/: per-object filter (association, visibility, occlusion by the gripper, held_est), producing EstimatedState with a separate perception_uncertainty scalar. Outcome verification works from estimated state.
3. Visual debug output: annotated frame saved per step (detections, estimated positions, bins).
4. Randomisation of lighting, camera jitter, blur and noise during validation.
5. Strengthen the import-boundary lint into a test over the real import graph.

ACCEPTANCE (proposed; report measured values)
- On 500 seeded validation episodes under nominal and randomised conditions: detection recall and colour-class accuracy at or above 98%, position error reported as median and p95 in mm (proposed p95 target 10 mm), bin identification 100%.
- Estimator runs with no ground-truth import (lint passes) and handles scripted occlusion cases (gripper over a cube, cube in bin).
- Perception plus estimation latency per frame is measured and reported.

REQUIRED TESTS: tests/perception/test_synthetic_images.py, tests/perception/test_calibration_roundtrip.py, tests/estimation/test_occlusion_cases.py, tests/integration/test_pipeline_rendered.py, tests/test_repo_lint.py.

GATE: tests pass; docs/reports/M2_report.md; tag m2-pass. Blender work becomes allowed only after this tag. Stop.
P5: Recorder, dataset, baselines, batch runner (M3)
CONTEXT: read CLAUDE.md and plan sections 6 and 9. M2 must be tagged m2-pass.

TASKS
1. dataset/: recorder for EstimatedState transitions, actions, events and timestamps; GroundTruthLabels stored in separate shards; manifest.json with schema_version, renderer backend and version, config hash, environment fingerprint and estimates_source (pipeline or noise_model); splits by episode seed (train, val, test-in-distribution, OOD per plan section 9).
2. Teacher and baselines: A (scripted IK, open loop) and A+ (IK with the same failure monitors and fixed retry). Add noise injection and failure-seeking exploration to the teacher.
3. Batch runner: multiprocessing with spawn, one simulator and renderer per worker, resumable, safe shutdown, outputs to EDGEGUARD_DATA_DIR.
4. dataset/noise_model.py: fits perception residuals from a rendered subset (Plan B) and a validation script comparing models trained on synthetic vs pipeline estimates.
5. LeRobot-format export adapter (schema test only; no hardware claims).

ACCEPTANCE (proposed; report measured values)
- 500 episodes run unattended; the manifest verifies; failure-transition fraction is reported (proposed target at least 25%).
- Baseline A and A+ metrics table with Wilson intervals for success, completion time and attempts per object.
- Killing and restarting a worker mid-run loses no completed episode and duplicates none.
- Status of PS-1 items G1-G5 is recorded in the report as known or unresolved.

REQUIRED TESTS: tests/dataset/test_manifest.py, tests/dataset/test_split_by_seed.py, tests/dataset/test_gt_separation.py, tests/runner/test_resume_after_kill.py, tests/baselines/test_a_vs_aplus.py.

GATE: tests pass; docs/reports/M3_report.md; tag m3-pass; stop.
P6: World model, analytic dynamics, CEM planner (M4a)
CONTEXT: read CLAUDE.md and plan sections 6 and 7. M3 must be tagged m3-pass.

TASKS
1. world_model/: loaders returning EstimatedBatch and LabelBatch as separate types; the ensemble (M=5; per-object encoder, pooling, trunk, probabilistic heads for estimated-state deltas, held/slip/collision/placed_ok logits, visible logits); Gaussian NLL plus BCE with class weights plus multi-step rollout loss; seeded training with checkpoints containing config, dataset hash and normalisers; GPU and CPU paths.
2. The shared DynamicsModel.rollout interface and AnalyticDynamics implementing it with estimated inputs only (plan section 6).
3. planner/: batched CEM (warm start, elites, risk-aware aggregation, cost terms from plan section 7) with a task assigner; log predictions for later comparison.
4. Measure planning latency on GPU and CPU.

ACCEPTANCE (proposed; report measured values)
- Overfit test: the model drives loss on 64 samples below a stated threshold.
- Validation and test metrics reported at horizons 1, 5 and 10: object-pose MAE against the estimator's next state, event AUROC and Brier score, and ensemble-variance calibration. AnalyticDynamics is evaluated on the same data. A shuffled-weights model must be clearly worse than the trained one.
- CEM finds the known optimum on a toy dynamics problem within tolerance.
- CPU and GPU outputs for the same inputs agree within 1e-4.
- Latency numbers are reported against the 100 ms (GPU) and 200 ms (CPU) targets; if missed, report the gap.

REQUIRED TESTS: tests/world_model/test_forward_rejects_ground_truth.py, test_shapes.py, test_overfit.py, test_checkpoint_roundtrip.py, test_cpu_gpu_agreement.py, tests/planner/test_cem_toy.py, tests/world_model/test_analytic_uses_only_estimated.py.

GATE: tests pass; docs/reports/M4a_report.md; tag m4a-pass; stop.
P7: Safety governor, recovery and end-to-end episode (M4b)
CONTEXT: read CLAUDE.md and plan sections 7 and 8. M4a must be tagged m4a-pass.

TASKS
1. safety/: governor with its own kinematics from RobotSpec; rules for joint limits, velocity/acceleration/jerk, workspace box, swept-volume collision using estimated state plus margin, grasp and release preconditions, uncertainty gate, watchdogs; verdicts APPROVE, CLIP, VETO, ESTOP (latched). It must not import world_model or planner.
2. execution/: phase tracker, failure monitors (grasp failure, slip, drop, collision, misplacement, perception loss) and the recovery state machine with retry limits.
3. Closed-loop EDGEGUARD mode wiring perception, estimator, planner, governor, executor and outcome verification; log predictions beside actual outcomes.
4. CLI `run_demo_episode` producing a log and annotated frames.

ACCEPTANCE (proposed; report measured values)
- Hypothesis fuzzing: zero limit or workspace violations leave the governor across at least 100,000 random and adversarial actions.
- Mutation test: disabling any one rule makes at least one test fail.
- Fault injection (stale perception, NaN actions, planner timeout, link loss) always ends in a safe state with a logged reason.
- At least one full autonomous multi-object pick-and-place completes in EDGEGUARD mode using the real pipeline, and 20 seeded episodes run without unhandled exceptions. Report the success rate without interpretation.
- Every non-APPROVE verdict is logged with the violated rule.

REQUIRED TESTS: tests/safety/test_fuzz.py, test_mutations.py, test_fault_injection.py, tests/execution/test_monitors.py, tests/integration/test_e2e_episode.py.

GATE: tests pass; docs/reports/M4b_report.md; tag m4-pass; stop.
P8: Evaluation protocol and ablations (M5)
CONTEXT: read CLAUDE.md and plan section 9. M4 must be tagged m4-pass.

TASKS
1. Commit docs/protocol.yaml BEFORE running anything: suites (Nominal, Perturbed, Disturbance, OOD factors a-e), methods (A, A+, B and the ablations in plan section 9), seeds, sample sizes and the success thresholds. Record its git hash in every result file.
2. eval/: paired runner (same seeds across methods), metrics (success, per-object accuracy, completion time, attempts, recovery rate, safety violations, prediction error, latency, resource use), Wilson intervals, paired bootstrap, and a report generator producing tables and figures.
3. Include the analytic-dynamics and untrained-model ablations and the no-governor ablation.

ACCEPTANCE
- The full protocol runs unattended and a re-run reproduces results within a stated tolerance.
- The report shows every suite and method, including those where EDGEGUARD loses, and states pass or fail against the pre-committed thresholds. No cherry-picking, no post-hoc threshold changes.
- Simulation metrics are labelled as such; nothing is described as physical validation.

REQUIRED TESTS: tests/eval/test_paired_seeds.py, test_stats.py (known cases), test_protocol_hash_recorded.py, test_report_generation.py.

GATE: tests pass; docs/reports/M5_report.md; tag m5-pass; stop.
P9: API and dashboard (M6a)
CONTEXT: read CLAUDE.md and plan section 4. Audit the existing EDGEGUARD frontend (if present) and reuse sound parts. M4 must be tagged m4-pass.

TASKS
1. api/: FastAPI REST for start, pause, resume, reset, scenario and mode (manual or autonomous), WebSocket streams for state, camera frames with perception overlay, predictions vs actual, safety events and task status; manual control must pass through the governor.
2. Dashboard: camera view with detections, predicted vs actual, planned trajectory, safety indicators, episode history and replay, failure-injection controls. Mostly visual, little text.
3. Safe shutdown and reconnection handling.

ACCEPTANCE (proposed; report measured values)
- All controls work end to end; reconnecting after a dropped WebSocket restores the view.
- Simulation step-time statistics with and without dashboard clients differ by less than 5%.
- Replay of a stored episode reproduces its recorded outcome.

REQUIRED TESTS: tests/api/test_endpoints.py, test_reconnect.py, test_manual_goes_through_governor.py, tests/api/test_sim_timing_isolation.py.

GATE: tests pass; docs/reports/M6a_report.md; tag m6a-pass; stop.
P10: Blender viewer and sync tests (M6b)
CONTEXT: read CLAUDE.md and plan section 4. Both m2-pass and m6a-pass tags must exist. Blender 5.1 or newer from EDGEGUARD_BLENDER_EXE. Blender MCP, if used, is dev-time only: document it in dev/blender_mcp/ and keep it out of the runtime lockfile and the demo.

TASKS (in this order)
1. Conventions first: confirm world frame, quaternion order and unit scale in contracts/transforms and add the tests below before any visual work.
2. tools/export_blender_assets: export meshes (vertices, faces, MJCF scale applied) from the compiled MuJoCo model; Blender transforms are geom world poses.
3. viewers/blender/edgeguard_viewer: stdlib-only UDP receiver, modal timer, newest-frame-wins, interpolation by sim_time, overlay collections, and commands sent to the REST API only. No imports from simulation code.
4. Backend UDP publisher at 30 Hz with seq numbers and repeated events.
5. Only after the sync tests pass: scene polish, lighting and camera presets.

ACCEPTANCE (proposed; report measured values)
- Pure-Python transform tests pass.
- Headless Blender test (blender --background --python tests/blender/test_sync.py) over zero, mid-range, each joint at both limits, 5 seeded random poses and gripper a = 0, 0.5, 1: geom matrix_world and EE marker match MuJoCo within 1e-5 m and 1e-4 rad; mesh vertices within 0.1 mm.
- Camera projection test within 1 pixel.
- Replay determinism: the same trajectory gives identical transforms within tolerance.
- Killing Blender mid-run does not affect the simulation; step-time statistics with and without the viewer stay within 5%.
- Viewer frame rate measured and reported.

REQUIRED TESTS: tests/contracts/test_transforms.py, tests/blender/test_sync.py, test_camera_projection.py, test_replay.py, tests/api/test_viewer_isolation.py.

GATE: tests pass; docs/reports/M6b_report.md; tag m6-pass; stop. If the add-on proves unstable on Blender 5.x, report it and keep the dashboard as the primary view.
P11: Freeze, offline bundle and rehearsal (M7)
CONTEXT: read CLAUDE.md. m5-pass and m6-pass must exist. Ask me for the current status of PS-1 items G1-G5 before starting; do not assume answers.

TASKS
1. Freeze dependencies. Build an offline bundle: wheel cache, Blender installer path, built frontend, vendored robot assets, checkpoints and datasets, plus a scripted cold start (scripts\setup.ps1 and scripts\run_all.ps1).
2. Write README, architecture and install docs, a demo script, and a limitations section stating that all results are simulation results and listing the unresolved competition items.
3. Only if I confirm hardware is required (G1): add a RealRobotInterface stub for the SO-101 tested against a mock, with the gripper convention flagged unverified. Otherwise skip.
4. Package a ZIP of the project excluding .venv and large intermediates, with a manifest.

ACCEPTANCE (proposed; report measured values)
- Cold start on a clean checkout without internet completes in under 10 minutes and runs the demo episode.
- Three consecutive rehearsal runs complete without manual intervention; log each.
- The ZIP restores and passes `uv run pytest -q` on a clean machine or clean folder.

REQUIRED TESTS: tests/e2e/test_cold_start.py, tests/e2e/test_demo_three_runs.py, tests/test_package_manifest.py.

GATE: tests pass; docs/reports/M7_report.md; tag m7-pass.

