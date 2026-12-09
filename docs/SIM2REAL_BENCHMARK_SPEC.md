# DragonBot V0.2 — Close-to-Real Manipulation Benchmark & Sim-to-Real API Spec

> **Purpose:** Grounded specification, plug-and-play Sim/Real Python API contract, verifiable close-to-real MuJoCo benchmark (`dragonbot_grasp_bench`), and ready-to-paste task prompt for exploring multi-object / multi-state grasping strategies (structured code controllers, residual RL, or tiny VLA policies) that transfer directly onto physical DragonBot V0.2.
> **Created:** `2026-12-07` | **Grounded In:** Verified Task 1–3 calibration (`1.87 mm` arm RMS, `0.26–1.41 px` 3-cam hand-eye) + Tier 0 real-hardware bottle & shoe trials (`logs/tier0/`).

---

## 1. Ground-Truth Real-World Setup & Historical Artifacts

Every parameter in the benchmark MUST derive from these verified repo files rather than invented estimates:

| Component | Authoritative Repo Path | Verified Real-World Facts |
|---|---|---|
| **Robot MJCF & Calibrated Extrinsics** | `simulation/dragonbot/dragonbot.xml` | TidyBot2 base `550×510×378.7 mm`; `yam_mount` `1.87 mm` RMS (`J4=-5.50°` baked in `link_4`); `aero_hand_mount` `[+0.009,+0.006,+0.052] m`; calibrated `head_cam`, `wrist_cam`, `base_cam`; `wrist_d435_col` box. |
| **3-Camera Intrinsics & Extrinsics** | `config/cameras.yaml`, `config/t_base_yam.json` | `head_cam` D455 (`640×480`, `fx=384.4`, OCC/Tare flashed `0.10°` flat, `4.4 mm` std, `85%` valid); `wrist_cam` D435 (`640×480`, `+0.3 mm` depth, rigid across `J6 ∈ [-73°, +93°]`); `base_cam` C930e (`640×480` RGB, `fx=507.8`). |
| **3D Self-Collision & Floor Guard** | `simulation/dragonbot_digital_twin/collision_guard.py` | `15 mm` body margin, `4 mm` 2-hop wrist margin, `5–15 mm` floor margin; mandatory transit `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]` for any move to/from `home [0..0]`. |
| **3D Operating Range & Floor Sweet Spot** | `simulation/dragonbot_workspace/workspace_cache.json` | Shoulder `[+0.1353,+0.0162,+0.4894] m`, `R=0.837 m`, front bumper `x=+0.275 m`. Floor (`z=4–10 cm`) safe `x ∈ [0.469, 0.740] m` (`|y|<=0.15 m`); **sweet spot `x ∈ [0.54, 0.70] m, y ∈ [-0.14, +0.14] m`**. |
| **Aero Hand Return-Spring Baseline** | `logs/tier0/hand_calib/hand_sweep_empty_v2.json` | 7-actuator order `[thumb_abd, thumb_cmc, thumb_mcp_ip, index, middle, ring, pinky]`. Cap `thumb_abd <= 74°` & `thumb_cmc_flex <= 15°` (`~40°` stop). Empty return-spring currents: `0%` `<=81 mA`, `30%` `314–438 mA`, `55%` `388–572 mA`, `75%` `580–899 mA`, `90%` `651–1069 mA`. |
| **Real Hardware Bottle & Shoe Traces** | `logs/tier0/bottle_test/`, `logs/tier0/shoe_test/`, `logs/tier0/shoe_topdown_scan/` | `bottle_side_grasp10` (`520 g` Kirkland PET bottle: `39.6 mA` zero-bump L-mitt alignment, slipped on lift); `shoe_collar_grasp1/2` (`280 g` olive ASICS 25 cm shoe: rotated `45°` & dragged `12 cm` at `50%` curl, then tripped `1500 mA` bridge latch at `2096 mA` on rigid heel cup at `78%` min-curl). |
| **Live Hardware Bridge & Camera Client** | `simulation/dragonbot_digital_twin/twin_client.py`, `scripts/hardware/camera_client.py`, `scripts/manipulation/tier0_characterize.py` | Control bridge `127.0.0.1:18765` (single TCP client, `0.6 s` watchdog → 30 Hz background heartbeat required); RGB-D camera server `127.0.0.1:18775`; Vive ground-truth UDP `:19877`. |

---

## 2. Unified Plug-and-Play Sim/Real API Interface

Any controller, state machine, or learned/VLA policy developed in the next session MUST target this exact interface (`manipulation/api.py`) so switching from MuJoCo benchmark to real DragonBot is a **one-line environment swap** (`SimDragonbotEnv` ↔ `RealDragonbotEnv`).

### 2.1 Core Data Contracts (`manipulation/api.py`)

```python
from dataclasses import dataclass, field
from typing import Dict, Literal, Optional, Protocol
import numpy as np


@dataclass
class CameraFrame:
    """Calibrated RGB-D frame matching both MuJoCo Renderer and :18775 camera_client."""
    rgb: np.ndarray                      # (480, 640, 3) uint8 RGB
    depth_m: Optional[np.ndarray]        # (480, 640) float32 meters (0/NaN=invalid); None for base_cam
    K: np.ndarray                        # (3, 3) float64 intrinsics matching current resolution
    T_base_cam: np.ndarray               # (4, 4) float64 camera pose in base_link (OpenCV optical frame: +Z fwd, +X right, +Y down)
    timestamp_s: float


@dataclass
class Observation:
    """Strictly realistic observation available on BOTH Sim and Real DragonBot (NO oracle object state)."""
    timestamp_s: float
    yam_q: np.ndarray                    # (6,) float64 rad (matches dragonbot.xml signs & J4=-5.50 deg)
    yam_dq: np.ndarray                   # (6,) float64 rad/s
    hand_actuations_deg: np.ndarray      # (7,) float64 deg: [thumb_abd, thumb_cmc, thumb_mcp_ip, index, middle, ring, pinky]
    hand_currents_ma: np.ndarray         # (7,) float64 mA (includes return-spring + contact load)
    hand_temps_c: np.ndarray             # (7,) float64 degC
    hand_latched: bool                   # True if Robot-PC/sim overcurrent latch fired
    cameras: Dict[str, CameraFrame]      # Keys: "head_cam", "wrist_cam", "base_cam" (on-demand or streaming)
    base_pose_world: Optional[np.ndarray] = None  # (3,) [x, y, yaw] from Vive :19877 or sim; None when Base OFF
    task_instruction: str = ""           # Natural-language prompt for VLA / semantic selectors


@dataclass
class Action:
    """Unified command accepted by both SimDragonbotEnv and RealDragonbotEnv."""
    yam_q_target: Optional[np.ndarray] = None       # (6,) rad; rate-limited <= 0.22 rad/s & CollisionGuard-checked
    hand_sliders: Optional[np.ndarray] = None       # (6,) [thumb_abd, thumb_flex, index, middle, ring, pinky] in [0, 1]
    hand_q16: Optional[np.ndarray] = None           # Optional direct 16-DOF rad override (converted via same thumb_cmc <= 15 deg clamp)
    hand_torque_limit_ma: Optional[np.ndarray] = None  # Optional (7,) per-actuator soft current/torque cap (mA) for compliant grasp
    base_vel_local: Optional[np.ndarray] = None     # (3,) [vx, vy, wz] in base frame (MUST be None in stationary sweet-spot mode)
    request_cameras: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam")  # Allow skipping unused cams for speed


@dataclass
class StepInfo:
    collision_blocked: bool = False
    min_clearance_m: float = 1.0
    hand_net_contact_ma: np.ndarray = field(default_factory=lambda: np.zeros(7))  # |I_meas| - I_empty(act)
    safety_event: Optional[str] = None
    extra: Dict[str, float] = field(default_factory=dict)


class DragonbotManipEnv(Protocol):
    def reset(self, *, task_instruction: str = "") -> Observation: ...
    def step(self, action: Action, duration_s: float = 0.05) -> tuple[Observation, StepInfo]: ...
    def get_observation(self, cameras: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam")) -> Observation: ...
    def safe_park(self) -> None: ...
    def close(self) -> None: ...


class GraspPolicy(Protocol):
    """Any strategy (heuristic code, visual-servoing FSM, RL, or tiny VLA) implements this."""
    name: str
    def reset(self, task_instruction: str, env_info: Dict) -> None: ...
    def act(self, obs: Observation) -> tuple[Action, Literal["running", "succeeded", "failed"]]: ...
```

### 2.2 Safety & Hardware Contract Enforced Inside BOTH `SimDragonbotEnv` and `RealDragonbotEnv`
1. **Unfold Transit Invariant:** Any reset/park move crossing between `home [0..0]` and any elevated/observation pose MUST transit through `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]`.
2. **CollisionGuard Gate:** Every `yam_q_target` is checked with `DragonbotCollisionGuard` (`self_margin >= 15 mm`, `wrist_2hop >= 4 mm`, `floor_margin >= 5 mm` during grasp / `15 mm` during transit). Unsafe commands are rejected (`collision_blocked = True`) rather than executed.
3. **YAM Rate Limit & Heartbeat:** `|dq| <= 0.22 rad/s` (default real) / configurable in sim; `RealDragonbotEnv` owns a 30 Hz background heartbeat thread to `127.0.0.1:18765` and drop-proof `safe_park()` inside `finally:`.
4. **Aero Hand Mechanical Safety Clamp:** Always enforce `thumb_abd >= 0.105` (`~10°`, off `0°` stop), `thumb_abd <= 0.74` (`~74°`), and `thumb_cmc_flex <= 15°` (so `act[1] <= 33°`, avoiding the `~40°` mechanical stop).
5. **Recommended Robot-PC Bridge Upgrade Before Next Real Hardware Test (`dragonbot_mac_bridge.py` / `aero_hand_node.py`):**
   - Current hardware bottleneck: `dragonbot_mac_bridge.py` latches open at `1500 mA` for `0.8 s`, while empty return springs already draw `750–1070 mA` at `75–90%` curl.
   - **Required firmware/bridge improvement:** Add an explicit `hand_torque_limit_ma` / `grasp_mode` channel (or Feetech HLS3606M Goal Torque / Current Limit register write) AND raise active-grasp sustained latch to `2200–2500 mA` while enforcing a strict **thermal guard (`T >= 48 °C` → latch open)** and **net-current telemetry** (`I_meas - I_empty(act)`). Sim MUST test both the current `1500 mA` limit (baseline) and the upgraded `2300 mA` torque-limited mode!

---

## 3. Close-to-Real Verifiable Benchmark Suite (`simulation/dragonbot_grasp_bench/`)

The legacy `simulation/dragonbot_shoe_tidy/` simulation was too optimistic (`90 g` shoe, `friction = 1.25`, oracle object pose, no Aero Hand return-spring current limit). The new benchmark fixes every gap directly from our `2026-12-07` real measurements.

### 3.1 Realistic Physics & Sensor Fidelity Requirements
1. **Robot Model:** Load the exact calibrated `simulation/dragonbot/dragonbot.xml` (do not fork kinematics or camera extrinsics).
2. **Realistic Aero Hand Contact & Current Model:**
   - **Fingertip friction sweep (2 mandatory regimes):**
     - `bare_tips` (current real hardware): `condim=4`, sliding `μ_slide ∈ [0.30, 0.45]`, torsional `μ_spin = 0.005`, compliant contact `solref=(0.015, 1.0)`.
     - `silicone_pads` (low-cost hardware upgrade ablation): `μ_slide ∈ [0.75, 0.95]`, `μ_spin = 0.015`.
   - **Empirical current estimator:** Map each MuJoCo actuator angle `act_deg` and contact torque `tau_contact` to simulated motor current:
     $$I_{\text{sim},i} = I_{\text{empty},i}(\text{act}_i) + k_{\text{mA/Nm}} \cdot |\tau_{\text{contact},i}|$$
     calibrated directly against `logs/tier0/hand_calib/hand_sweep_empty_v2.json` and the real rigid-contact traces in `bottle_side_grasp10_result.json` / `shoe_collar_grasp1..2_result.json`.
   - **Bridge Overcurrent Latch Emulator:** Replicate `dragonbot_mac_bridge.py`'s exact debounce (`> I_latch` for `0.8 s` or `> 4500 mA` for `0.35 s` → `hand_latched = True`, auto-open to `0%`), testable at both `I_latch = 1500 mA` (current bridge) and `I_latch = 2300 mA` (upgraded torque-limited bridge).
3. **Realistic Sensor Noise (No Oracle Poses!):**
   - Render RGB + metric depth from `head_cam`, `wrist_cam`, and `base_cam` using `dragonbot.xml` calibrated cameras.
   - Inject measured RealSense depth noise (`σ_z = 2–4 mm` on `wrist_cam` D435, `4–5 mm` + `12%` random edge/specular dropouts on `head_cam` D455, and `±3 mm` extrinsic jitter for robustness).
   - **Strict Anti-Cheat Rule:** Policies receive ONLY `Observation` (RGB-D images + proprioception + currents). Ground-truth object pose is accessible ONLY to the benchmark grader.

### 3.2 Benchmark Object & Physical-State Matrix (Floor Sweet Spot)
All episodes spawn the target object inside DragonBot's verified floor sweet spot:
- **Sweet-spot position distribution:** `x ∈ [0.54, 0.70] m`, `y ∈ [-0.14, +0.14] m`, `z = floor (0.0 m)` (plus an optional **Extended Reach** stress tier `x ∈ [0.48, 0.73] m, y ∈ [-0.20, +0.20] m`).
- **Floor material:** Garage epoxy floor (`z = 0.0`, `μ_floor ∈ [0.45, 0.65]`, speckled gray texture matching real garage photos in `logs/tier0/`).

| Object Family | Realistic Physical Properties | Tested Physical States (Randomized `yaw ∈ [0, 360°)`) | Real-World Failure Mode Being Benchmarked |
|---|---|---|---|
| **1. Water Bottle (PET)** | `65 mm` dia × `200 mm` tall, **half-full `250 g`** and **full `520 g`**, smooth PET (`μ_obj = 0.25–0.35`, slight neck taper & cap) | **(a) Upright standing**; **(b) Lying horizontal** (any yaw) | `bottle_side_grasp1..10`: front-rim bump, thumb knock, slick vertical slip under `520 g`, lying-flat scoop-from-floor |
| **2. Running Shoe (Hollow Collar)** | `250 mm` L × `95 mm` W × `90 mm` H, **`280–350 g`**, **compound multi-geom mesh with hollow collar cavity (`~70×80 mm`, `60 mm` deep)**, rigid heel counter, soft upper (`μ_obj = 0.55–0.75`) | **(a) Upright** (any yaw); **(b) On-side (left or right)**; **(c) Upside-down / flipped** | `shoe_collar_grasp1/2`: collar-cavity insertion vs. rigid heel-cup overcurrent latch (`2096 mA`), downward-finger slip, non-upright recovery |
| **3. Reference Box / Mug (Sanity Control)** | `70×70×110 mm` (`250 g`, `μ = 0.55`) or hollow mug (`300 g`) | **(a) Upright**; **(b) Lying on side** | Isolates perception/IK bugs from extreme low-friction or deformable-shoe physics |

### 3.3 Objective Verifiable Grading Rubric
Each episode runs up to `45 s` sim time and is graded strictly automatically:

| Metric | Pass Criterion | Notes |
|---|---|---|
| **G1. Safety & Clearance** | `0` `CollisionGuard` violations, `0` base/wrist floor strikes (`min_clear >= 5 mm`), `0` `hand_latched` events | Hard fail on any latch or arm/camera floor hit |
| **G2. Clean Approach** | Object center moves `< 2.5 cm` and tilts `< 12°` prior to deliberate contact/scoop phase | Catches thumb/finger pre-grasp knocks (unless policy explicitly declares a deliberate `push_to_scoop` primitive) |
| **G3. Grasp & Stable Lift** | Object lowest point rises **`>= 0.15 m`** above floor AND stays **`>= 0.12 m`** for **`>= 3.5 s`** continuously | Directly tests against `bottle_side_grasp10` & `shoe_collar_grasp1` vertical-slip failures |
| **G4. Controlled Placement & Retreat** | Object returned gently (`impact_vel < 0.25 m/s`) within `±5 cm` of target drop zone (`upright` when requested) and arm retreats cleanly to `unfold` without knocking object over | Verifies full pick-lift-place cycle |
| **G5. Electrical / Thermal Envelope** | Peak sustained net current & total current logged per finger; `0` violations of active-mode current cap (`1500 mA` baseline or `2300 mA` upgraded) | Ensures direct hardware transfer safety |

**Deployment Gate (Before Returning to Physical DragonBot):**
- **Tier A (Baseline Code / Visual-Servoing / Policy):** `>= 80%` pass rate across **>= 10 seeds × every `(object, state)` cell** (`>= 100` episodes total) with `0` safety violations, verified via saved MP4 rollout videos (3-cam + side external view) and JSON telemetry summaries.
- **Ablation Report Required:** Benchmark MUST report a clear 2×2 comparison table:
  `{bare_tips (μ=0.35), silicone_pads (μ=0.85)} × {1500 mA current bridge, 2300 mA torque-limited bridge}`
  so we know quantitatively whether software strategy alone solves real-world lifting or which hardware/bridge upgrade unlocks `>= 80%` success.

---

## 4. Exploration Directions to Evaluate in the Next Session
1. **Sweet-Spot Pose & Strategy Taxonomy (Code Primitives):**
   - For each object/state inside `x ∈ [0.54, 0.70] m, |y| <= 0.14 m`, discover the highest-margin wrist orientation + grasp primitive:
     - *Upright bottle:* Under-neck/waist power wrap vs. wrist-pitched cradle scoop vs. compliant closed-loop slip-keeper (`re-tighten on ΔI < -150 mA` during lift).
     - *Lying bottle:* Top-down orthogonal cradle-pinch with thumb tucked low (`J5/J6` aligned to cylinder axis).
     - *Upright shoe:* Collar J-hook + wrist upward pitch-scoop (turning gravity into passive finger-hook retention rather than pure friction clamping) vs. midfoot/arch power wrap.
     - *On-side / upside-down shoe:* Midfoot pinch-flip or sole-edge scoop-and-cradle.
2. **Perception-to-Action Architecture Comparison (Same `GraspPolicy` API):**
   - **Baseline 1 (Structured RGB-D Perception + Strategy Selector + Closed-Loop Tactile/Current Grasp Controller):** Fast, interpretable, zero training data, uses `wrist_cam` D435 top-down scan + PCA/point-cloud state classification (`upright / on-side / lying / flipped`).
   - **Baseline 2 (Tiny Learned Policy / Residual VLA or Diffusion/ACT Policy):** Trained on successful sim demonstrations from Baseline 1 + domain randomization (and optionally augmented with Quest 3 human demos later) mapping `(wrist_cam + head_cam + proprio + hand_currents) -> (Δee_pose, hand_sliders)` to handle subtle contact adaptation and recovery on slip.

---

## 5. Ready-to-Paste Task Prompt for the Next Session

Copy and paste the block below directly into a new session inside `/Users/xiaolongli/projects/code/tidyverse-hand`:

```text
Let's continue DragonBot V0.2 real-world manipulation development in `/Users/xiaolongli/projects/code/tidyverse-hand`.

First, read these grounding files so you have the exact calibrated hardware baseline, measured Tier 0 failures, and full benchmark/API contract:
1. `docs/KNOWLEDGE_BASE.md`
2. `docs/LESSONS_LEARNED.md`
3. `docs/devlog/2026-12-07_tier0_grasp_characterization_and_workspace.md`
4. `docs/SIM2REAL_BENCHMARK_SPEC.md`
5. `simulation/dragonbot_workspace/workspace_cache.json` and `logs/tier0/hand_calib/hand_sweep_empty_v2.json`

Context summary:
- Our kinematics (`T_base_yam` 1.87 mm RMS), 3 cameras (`head_cam` D455, `wrist_cam` D435, `base_cam` C930e), and 3D workspace sweet spot (`x ∈ [0.54, 0.70] m, y ∈ [-0.14, +0.14] m`) are verified on real hardware (Base OFF).
- However, all our Tier 0 real-hardware bottle (`~520 g` full PET) and shoe (`~280 g` hollow-collar ASICS) grasps aligned to mm accuracy yet failed on lift due to: (a) Aero Hand return springs eating 60–80% of the `1500 mA` bridge latch (`750–1070 mA` empty at 75–90% curl), (b) high position-servo stiffness spiking `2096 mA` on rigid contact, (c) slick fingertip friction (`μ ≈ 0.30–0.40`), and (d) no closed-loop slip/scoop strategy across different object states.

Your mission in this session (simulation-first, NO real hardware actuation unless I explicitly ask):
1. **Implement the Unified Plug-and-Play API (`manipulation/api.py` + `RealDragonbotEnv` adapter skeleton + `SimDragonbotEnv`)** exactly matching `docs/SIM2REAL_BENCHMARK_SPEC.md` so any `GraspPolicy` runs identically in MuJoCo and on real DragonBot (`:18765` + `:18775`) with `DragonbotCollisionGuard`, `unfold` transit, and `thumb_cmc_flex <= 15°` clamping enforced in both.
2. **Build the Close-to-Real Verifiable Benchmark (`simulation/dragonbot_grasp_bench/`)** using the calibrated `simulation/dragonbot/dragonbot.xml`:
   - Realistic objects: PET water bottle (`250 g` half & `520 g` full; upright + lying flat) and realistic hollow-cavity running shoe (`280–350 g`; upright, on-side, upside-down), randomized inside the floor sweet spot `x ∈ [0.54, 0.70] m, |y| <= 0.14 m`.
   - Realistic Aero Hand physics: return-spring + contact current model fitted to `logs/tier0/hand_calib/hand_sweep_empty_v2.json`, real `dragonbot_mac_bridge.py` debounce latch emulator, noisy camera-only RGB-D observations (NO oracle object pose given to policies), and automated grading (`G1–G5`) + multi-view rollout videos.
   - Support a 2×2 hardware-realism matrix: `{bare_tips (μ=0.35), silicone_pads (μ=0.85)} × {1500 mA current bridge, 2300 mA torque-limited bridge}`.
3. **Explore & Benchmark Multi-State Grasping Strategies (and optionally a tiny learned/VLA residual policy):**
   - Start with a clean, modular camera-only **Strategy Controller** (top-down `wrist_cam` D435 scan → 3D geometry & physical-state classification → state-specific wrist pose + thumb/finger grasp primitive + wrist-scoop & closed-loop current/slip keeper during lift).
   - Iterate rigorously using rollout videos & failure telemetry across all `(object, state)` cells until we achieve `>= 80%` verifiable success rate (or clearly quantify which physical/bridge upgrade is strictly required for `520 g` bottles / rigid shoes).
   - Once the code strategy is rock-solid, evaluate whether a tiny vision/tactile residual policy (or VLA/ACT policy trained on benchmark rollouts) improves adaptability across novel poses/states under the exact same `GraspPolicy` API.
4. **Deliver a Plug-and-Play Real-Hardware Readiness Report:**
   - Full benchmark scoreboard across all `(object, state)` cells and the 2×2 friction/current-limit matrix, failure analysis videos, any minimal Robot-PC bridge patch needed (`dragonbot_mac_bridge.py` / `aero_hand_node.py`), and the exact one-line command to deploy the winning `GraspPolicy` onto real DragonBot.
```
