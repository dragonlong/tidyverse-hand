"""Decoupled Pick-and-Place Controller for Dragonbot (TidyBot2 + YAM + Aero Hand).

Uses damped-least-squares (DLS) Jacobian IK on the 6-DOF YAM arm for a given
TidyBot2 base pose, paired with smooth cosine-ramped joint/base trajectories
and real spatial-tendon + thumb-opposition Aero Hand grasping.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import mujoco
import numpy as np

from scene_builder import (
    DEFAULT_PICK_XY,
    DEFAULT_PLACE_XY,
    OBJ_HALF_H,
    TABLE_TOP_Z,
)

# Aero Hand actuator equilibrium / grasp presets:
# Order: [index, middle, ring, pinky, thumb_cmc_abd, th1_tendon, th2_tendon]
HAND_OPEN = np.array([0.107446, 0.108143, 0.107442, 0.109290, 0.15, 0.038356, 0.109869])
HAND_PREGRASP = np.array([0.107446, 0.108143, 0.107442, 0.109290, 1.25, 0.038356, 0.109869])
HAND_GRASP = np.array([0.068, 0.068, 0.068, 0.068, 1.35, 0.0285, 0.088])

Q_ARM_READY = np.array([0.0, 0.85, 1.25, -0.45, 0.0, 0.0], dtype=np.float64)


def _rot_err_vec(r_cur: np.ndarray, r_des: np.ndarray) -> np.ndarray:
  """Returns 3D world-frame rotation error vector from R_cur to R_des."""
  r_err = r_des @ r_cur.T
  q = np.zeros(4)
  mujoco.mju_mat2Quat(q, r_err.ravel())
  if q[0] < 0.0:
    q = -q
  sin_half = float(np.linalg.norm(q[1:]))
  if sin_half < 1e-9:
    return np.zeros(3)
  angle = 2.0 * math.atan2(sin_half, float(q[0]))
  return (angle / sin_half) * q[1:]


def solve_yam_ik(
    model: mujoco.MjModel,
    base_pose: np.ndarray,
    target_pos: np.ndarray,
    target_mat: np.ndarray,
    q_seed: np.ndarray,
    site_name: str = "hand_grasp_site",
    max_iters: int = 120,
    pos_tol: float = 1.5e-3,
    rot_tol: float = 2.0e-2,
) -> tuple[np.ndarray, float, float]:
  """Solves 6-DOF YAM arm IK for hand_grasp_site with base fixed at base_pose."""
  d_ik = mujoco.MjData(model)
  d_ik.qpos[:] = 0.0
  d_ik.qpos[0:3] = base_pose
  q = np.array(q_seed, dtype=np.float64).copy()
  site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
  j_low = model.jnt_range[3:9, 0]
  j_high = model.jnt_range[3:9, 1]

  jacp = np.zeros((3, model.nv))
  jacr = np.zeros((3, model.nv))
  damping = 1e-2

  pos_err = np.inf
  rot_err = np.inf
  for _ in range(max_iters):
    d_ik.qpos[3:9] = q
    mujoco.mj_forward(model, d_ik)
    e_pos = target_pos - d_ik.site_xpos[site_id]
    e_rot = _rot_err_vec(d_ik.site_xmat[site_id].reshape(3, 3), target_mat)
    pos_err = float(np.linalg.norm(e_pos))
    rot_err = float(np.linalg.norm(e_rot))
    if pos_err < pos_tol and rot_err < rot_tol:
      break
    mujoco.mj_jacSite(model, d_ik, jacp, jacr, site_id)
    J = np.vstack([jacp[:, 3:9], 0.5 * jacr[:, 3:9]])
    err = np.concatenate([e_pos, 0.5 * e_rot])
    JJt = J @ J.T + (damping**2) * np.eye(6)
    dq = J.T @ np.linalg.solve(JJt, err)
    step_norm = float(np.linalg.norm(dq))
    if step_norm > 0.25:
      dq *= 0.25 / step_norm
    q = np.clip(q + dq, j_low, j_high)

  return q, pos_err, rot_err


def palm_down_rot(pitch_down_deg: float = 25.0) -> np.ndarray:
  """Target world rotation for hand_grasp_site: palm facing down, pitched slightly down.

  In hand_palm / hand_grasp_site frame at j6=+pi/2, q_arm level:
    +X_palm = [0, +1, 0] (thumb left)
    +Y_palm = [0,  0, +1] (dorsal up -> palm faces -Z down)
    +Z_palm = [+1, 0,  0] (fingers forward +X)
  Pitching downward by pitch_down_deg rotates around world +Y (thumb axis).
  """
  th = math.radians(pitch_down_deg)
  # Base palm-down matrix (columns = X_palm, Y_palm, Z_palm in world)
  R0 = np.array([
      [0.0, 0.0, 1.0],
      [1.0, 0.0, 0.0],
      [0.0, 1.0, 0.0],
  ], dtype=np.float64)
  # Pitch down about world +Y: +X rotates toward -Z
  Ry = np.array([
      [math.cos(th), 0.0, math.sin(th)],
      [0.0, 1.0, 0.0],
      [-math.sin(th), 0.0, math.cos(th)],
  ], dtype=np.float64)
  return Ry @ R0


@dataclass
class PhaseSegment:
  name: str
  duration: float
  base_target: np.ndarray
  arm_target: np.ndarray
  hand_target: np.ndarray


@dataclass
class PickPlaceState:
  running: bool = False
  finished: bool = False
  phase_idx: int = 0
  phase_name: str = "IDLE"
  phase_t: float = 0.0
  total_t: float = 0.0
  base_start: np.ndarray = field(default_factory=lambda: np.zeros(3))
  arm_start: np.ndarray = field(default_factory=lambda: Q_ARM_READY.copy())
  hand_start: np.ndarray = field(default_factory=lambda: HAND_OPEN.copy())
  segments: list[PhaseSegment] = field(default_factory=list)


class DragonbotPickPlaceController:
  """Plans and executes a smooth mobile-base + YAM + Aero Hand pick-and-place."""

  def __init__(
      self,
      model: mujoco.MjModel,
      pick_xy: tuple[float, float] = DEFAULT_PICK_XY,
      place_xy: tuple[float, float] = DEFAULT_PLACE_XY,
  ) -> None:
    self.model = model
    self.pick_xy = tuple(pick_xy)
    self.place_xy = tuple(place_xy)
    self.state = PickPlaceState()
    self._obj_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "target_object")
    self._obj_qpos_adr = int(model.jnt_qposadr[
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "target_object_freejoint")
    ])
    self._hand_geom_ids = {
        g for g in range(model.ngeom)
        if model.body(model.geom_bodyid[g]).name.startswith("hand_")
    }
    self._obj_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "target_object_col")

  def reset_scene(self, data: mujoco.MjData, auto_start: bool = False) -> None:
    """Resets robot to ready pose and object to pick pad."""
    mujoco.mj_resetData(self.model, data)
    data.qpos[0:3] = [0.0, 0.0, 0.0]
    data.qpos[3:9] = Q_ARM_READY
    data.qpos[9:25] = 0.0
    data.qpos[self._obj_qpos_adr : self._obj_qpos_adr + 7] = [
        self.pick_xy[0], self.pick_xy[1], TABLE_TOP_Z + OBJ_HALF_H, 1.0, 0.0, 0.0, 0.0
    ]
    data.ctrl[0:3] = data.qpos[0:3]
    data.ctrl[3:9] = Q_ARM_READY
    data.ctrl[9:16] = HAND_OPEN
    mujoco.mj_forward(self.model, data)

    self.state = PickPlaceState(
        running=False,
        finished=False,
        phase_name="IDLE",
        base_start=data.qpos[0:3].copy(),
        arm_start=data.qpos[3:9].copy(),
        hand_start=HAND_OPEN.copy(),
    )
    if auto_start:
      self.start(data)

  def _plan_segments(self, data: mujoco.MjData) -> list[PhaseSegment]:
    """Plans base + IK arm + hand segments using live object position."""
    obj_pos = data.xpos[self._obj_body_id].copy()
    pick_x, pick_y = float(obj_pos[0]), float(obj_pos[1])
    place_x, place_y = float(self.place_xy[0]), float(self.place_xy[1])

    # Stand with TidyBot2 cleanly aligned in front of pick/place zones
    base_pick = np.array([pick_x - 0.50, pick_y, 0.0])
    base_place = np.array([place_x - 0.50, place_y, 0.0])

    R_grasp = palm_down_rot(pitch_down_deg=22.0)

    # Grasp heights for hand_grasp_site (which sits in front of palm center)
    # Note: object center is at TABLE_TOP_Z + OBJ_HALF_H = 0.525 m, top at 0.570 m
    z_hover = TABLE_TOP_Z + 2.0 * OBJ_HALF_H + 0.13
    z_grasp = TABLE_TOP_Z + OBJ_HALF_H + 0.005
    z_place = TABLE_TOP_Z + OBJ_HALF_H + 0.012
    # Small x offset so object seats deep inside palm pocket before finger curl;
    # fingers pull the cylinder ~2.8 cm toward the palm on closure, compensated on place.
    x_pocket_offset = 0.012
    x_place_offset = x_pocket_offset + 0.028

    q_hover_pick, e1, r1 = solve_yam_ik(
        self.model, base_pick,
        np.array([pick_x - 0.02, pick_y, z_hover]), R_grasp, Q_ARM_READY,
    )
    q_grasp, e2, r2 = solve_yam_ik(
        self.model, base_pick,
        np.array([pick_x + x_pocket_offset, pick_y, z_grasp]), R_grasp, q_hover_pick,
    )
    q_lift = q_hover_pick.copy()

    # Same relative arm posture at place (base translated laterally!)
    q_hover_place, e3, r3 = solve_yam_ik(
        self.model, base_place,
        np.array([place_x + x_place_offset, place_y, z_hover]), R_grasp, q_lift,
    )
    q_place, e4, r4 = solve_yam_ik(
        self.model, base_place,
        np.array([place_x + x_place_offset, place_y, z_place]), R_grasp, q_hover_place,
    )
    q_retreat = q_hover_place.copy()

    # Store IK diagnostics for inspection
    self.last_ik_errors = {
        "hover_pick": (e1, r1),
        "grasp": (e2, r2),
        "hover_place": (e3, r3),
        "place": (e4, r4),
    }

    return [
        PhaseSegment("1. Approach Base & Pre-Grasp", 1.8, base_pick, q_hover_pick, HAND_PREGRASP),
        PhaseSegment("2. Descend to Grasp",         1.2, base_pick, q_grasp,      HAND_PREGRASP),
        PhaseSegment("3. Close Aero Hand",          1.0, base_pick, q_grasp,      HAND_GRASP),
        PhaseSegment("4. Lift Object",              1.2, base_pick, q_lift,       HAND_GRASP),
        PhaseSegment("5. Transit to Target Pad",    2.2, base_place, q_hover_place, HAND_GRASP),
        PhaseSegment("6. Lower to Place",           1.2, base_place, q_place,     HAND_GRASP),
        PhaseSegment("7. Release Hand",             0.8, base_place, q_place,     HAND_PREGRASP),
        PhaseSegment("8. Vertical Retreat",         1.2, base_place, q_retreat,   HAND_OPEN),
        PhaseSegment("9. Return to Ready & Settle", 1.4, base_place, Q_ARM_READY, HAND_OPEN),
    ]

  def start(self, data: mujoco.MjData) -> None:
    """Plans from live state and starts executing pick-and-place."""
    segs = self._plan_segments(data)
    self.state = PickPlaceState(
        running=True,
        finished=False,
        phase_idx=0,
        phase_name=segs[0].name,
        phase_t=0.0,
        total_t=0.0,
        base_start=data.ctrl[0:3].copy(),
        arm_start=data.ctrl[3:9].copy(),
        hand_start=data.ctrl[9:16].copy(),
        segments=segs,
    )

  def step_control(self, data: mujoco.MjData) -> None:
    """Writes smooth cosine-ramped controls into data.ctrl on each sim step."""
    st = self.state
    if not st.running or not st.segments:
      return

    dt = self.model.opt.timestep
    seg = st.segments[st.phase_idx]
    st.phase_t += dt
    st.total_t += dt

    u = min(1.0, st.phase_t / max(seg.duration, 1e-6))
    s = 0.5 * (1.0 - math.cos(math.pi * u))

    data.ctrl[0:3] = st.base_start + s * (seg.base_target - st.base_start)
    data.ctrl[3:9] = st.arm_start + s * (seg.arm_target - st.arm_start)
    data.ctrl[9:16] = st.hand_start + s * (seg.hand_target - st.hand_start)

    if st.phase_t >= seg.duration:
      st.base_start = seg.base_target.copy()
      st.arm_start = seg.arm_target.copy()
      st.hand_start = seg.hand_target.copy()
      st.phase_idx += 1
      st.phase_t = 0.0
      if st.phase_idx >= len(st.segments):
        st.running = False
        st.finished = True
        st.phase_name = "DONE"
      else:
        st.phase_name = st.segments[st.phase_idx].name

  def measure_status(self, data: mujoco.MjData) -> dict:
    """Measures physical object pose, target error, and hand-object contacts."""
    obj_pos = data.xpos[self._obj_body_id].copy()
    obj_mat = data.xmat[self._obj_body_id].reshape(3, 3)
    target_xy = np.array(self.place_xy)
    xy_err = float(np.linalg.norm(obj_pos[:2] - target_xy))
    z_height = float(obj_pos[2] - TABLE_TOP_Z)
    upright_cos = float(obj_mat[2, 2])
    hand_contacts = 0
    for c in range(data.ncon):
      g1, g2 = int(data.contact[c].geom1), int(data.contact[c].geom2)
      if (g1 == self._obj_geom_id and g2 in self._hand_geom_ids) or (
          g2 == self._obj_geom_id and g1 in self._hand_geom_ids
      ):
        hand_contacts += 1
    return {
        "phase": self.state.phase_name,
        "running": self.state.running,
        "finished": self.state.finished,
        "obj_pos": obj_pos,
        "xy_err_m": xy_err,
        "z_above_table_m": z_height,
        "upright_cos": upright_cos,
        "hand_contacts": hand_contacts,
    }
