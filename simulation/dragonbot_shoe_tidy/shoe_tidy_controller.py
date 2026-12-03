"""Whole-body mobile manipulation controller for Dragonbot shoe tidying.

Hardware-synced control abstraction (1-to-1 with real Dragonbot ROS2 topics):
  - Base : body-frame holonomic Twist (vx, vy, wz) -> /spacemouse/cmd_vel
           with TidyBot2 velocity/acceleration limits & world integration
  - Arm  : 6-DOF YAM joint targets (joint1..joint6) -> /joint_states
  - Hand : 7 Aero Hand tendon/abduction actuators -> /right/actuator_control
           (and 16 measured/commanded joint angles -> /right/joint_control)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import mujoco
import numpy as np

from scene_builder import (
    DEFAULT_FLOOR_SHOE_XY,
    DEFAULT_FLOOR_SHOE_YAW_DEG,
    LEFT_SHOE_TARGET_XY,
    UPPER_TIER_Z,
    _euler_zyx_to_quat,
)
from shoe_assets import SHOE_TOTAL_H

# TidyBot2 physical holonomic base limits (matching base_controller.py & mujoco_env.py)
BASE_MAX_VEL = np.array([0.50, 0.50, 1.50], dtype=np.float64)   # [m/s, m/s, rad/s]
BASE_MAX_ACC = np.array([0.50, 0.50, 2.36], dtype=np.float64)   # [m/s^2, m/s^2, rad/s^2]

# Aero Hand actuator presets: [index, middle, ring, pinky, thumb_abd, th1, th2]
HAND_OPEN = np.array([0.107446, 0.108143, 0.107442, 0.109290, 0.15, 0.038356, 0.109869])
HAND_PREGRASP = np.array([0.107446, 0.108143, 0.107442, 0.109290, 1.30, 0.038356, 0.109869])
HAND_GRASP = np.array([0.062, 0.062, 0.062, 0.062, 1.45, 0.0275, 0.085])

Q_ARM_TRAVEL = np.array([0.0, 0.70, 1.45, -0.65, 0.0, 0.0], dtype=np.float64)

# ROS2 JointControl 16-DOF index order (matches mujoco_dragonbot_viewer.py)
HAND_JOINT_NAMES_16 = [
    "hand_right_thumb_cmc_abd",
    "hand_right_thumb_cmc_flex",
    "hand_right_thumb_mcp",
    "hand_right_thumb_ip",
    "hand_right_index_mcp_flex",
    "hand_right_index_pip",
    "hand_right_index_dip",
    "hand_right_middle_mcp_flex",
    "hand_right_middle_pip",
    "hand_right_middle_dip",
    "hand_right_ring_mcp_flex",
    "hand_right_ring_pip",
    "hand_right_ring_dip",
    "hand_right_pinky_mcp_flex",
    "hand_right_pinky_pip",
    "hand_right_pinky_dip",
]


@dataclass
class DragonbotCommand:
  """Hardware-equivalent command bundle matching Dragonbot's ROS2 interfaces."""

  base_cmd_vel: np.ndarray = field(default_factory=lambda: np.zeros(3))       # body-frame [vx, vy, wz]
  arm_joint_targets: np.ndarray = field(default_factory=lambda: Q_ARM_TRAVEL.copy())  # 6 YAM rad
  hand_actuator_targets: np.ndarray = field(default_factory=lambda: HAND_OPEN.copy()) # 7 Aero actuators


def _wrap_angle(a: float) -> float:
  return (a + math.pi) % (2.0 * math.pi) - math.pi


class HolonomicBaseController:
  """Body-frame holonomic Twist (vx, vy, wz) controller with TidyBot2 vel/acc limits.

  Mirrors the real TidyBot2 /spacemouse/cmd_vel -> base_controller.py pipeline:
    1. Converts world pose goal (x, y, th) into body-frame velocity command (vx, vy, wz),
       OR accepts a direct manual body-frame Twist (vx, vy, wz).
    2. Applies TidyBot2 physical velocity and acceleration limits per axis.
    3. Integrates body-frame (vx, vy, wz) into world-frame (x, y, th) using the
       exact holonomic kinematics in mujoco_dragonbot_viewer.py:
           dx = (vx * cos(th) - vy * sin(th)) * dt
           dy = (vx * sin(th) + vy * cos(th)) * dt
           dth = wz * dt
  """

  def __init__(
      self,
      max_vel: np.ndarray = BASE_MAX_VEL,
      max_acc: np.ndarray = BASE_MAX_ACC,
      kp_xy: float = 2.6,
      kp_th: float = 3.2,
  ) -> None:
    self.max_vel = np.array(max_vel, dtype=np.float64)
    self.max_acc = np.array(max_acc, dtype=np.float64)
    self.kp_xy = kp_xy
    self.kp_th = kp_th
    self.pose_cmd = np.zeros(3, dtype=np.float64)   # integrated [x, y, th]
    self.vel_body = np.zeros(3, dtype=np.float64)   # actual body-frame [vx, vy, wz]

  def reset(self, pose: np.ndarray) -> None:
    self.pose_cmd = np.array(pose, dtype=np.float64).copy()
    self.vel_body = np.zeros(3, dtype=np.float64)

  def _rate_limit_vel(self, vel_des: np.ndarray, dt: float) -> np.ndarray:
    vel_clamped = np.clip(vel_des, -self.max_vel, self.max_vel)
    max_dv = self.max_acc * dt
    dv = np.clip(vel_clamped - self.vel_body, -max_dv, max_dv)
    self.vel_body = self.vel_body + dv
    return self.vel_body.copy()

  def step_velocity(self, vel_body_des: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Steps directly from a body-frame holonomic Twist (vx, vy, wz)."""
    v = self._rate_limit_vel(vel_body_des, dt)
    th = float(self.pose_cmd[2])
    c, s = math.cos(th), math.sin(th)
    self.pose_cmd[0] += (v[0] * c - v[1] * s) * dt
    self.pose_cmd[1] += (v[0] * s + v[1] * c) * dt
    self.pose_cmd[2] = _wrap_angle(th + v[2] * dt)
    return self.pose_cmd.copy(), v

  def step_toward_pose(
      self, target_pose: np.ndarray, current_pose: np.ndarray, dt: float
  ) -> tuple[np.ndarray, np.ndarray]:
    """Closed-loop body-frame holonomic velocity tracking toward world target_pose."""
    err_w = target_pose[:2] - current_pose[:2]
    th = float(current_pose[2])
    c, s = math.cos(th), math.sin(th)
    # Rotate world XY error into robot body frame: Rz(-th) @ err_w
    err_bx = c * err_w[0] + s * err_w[1]
    err_by = -s * err_w[0] + c * err_w[1]
    err_th = _wrap_angle(float(target_pose[2]) - th)

    # Stopping-distance velocity profile so base decelerates cleanly without overshoot
    def _brake_vel(err: float, kp: float, a_max: float) -> float:
      v_p = kp * err
      v_stop = math.copysign(math.sqrt(2.0 * a_max * abs(err)), err)
      return v_p if abs(v_p) < abs(v_stop) else v_stop

    vx_des = _brake_vel(err_bx, self.kp_xy, float(self.max_acc[0]))
    vy_des = _brake_vel(err_by, self.kp_xy, float(self.max_acc[1]))
    wz_des = _brake_vel(err_th, self.kp_th, float(self.max_acc[2]))
    return self.step_velocity(np.array([vx_des, vy_des, wz_des]), dt)


def _rot_err_vec(r_cur: np.ndarray, r_des: np.ndarray) -> np.ndarray:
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


def _rz(yaw: float) -> np.ndarray:
  c, s = math.cos(yaw), math.sin(yaw)
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _ry(pitch: float) -> np.ndarray:
  c, s = math.cos(pitch), math.sin(pitch)
  return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rx(roll: float) -> np.ndarray:
  c, s = math.cos(roll), math.sin(roll)
  return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _hand_frame_rot(yaw: float, roll: float, pitch_down_deg: float) -> np.ndarray:
  r_pd = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)
  return _rz(yaw) @ _ry(math.radians(pitch_down_deg)) @ _rx(roll) @ r_pd


def solve_yam_ik(
    model: mujoco.MjModel,
    base_pose: np.ndarray,
    target_pos: np.ndarray,
    target_mat: np.ndarray,
    q_seed: np.ndarray,
    site_name: str = "hand_grasp_site",
    max_iters: int = 180,
    pos_tol: float = 1.2e-3,
    rot_tol: float = 1.5e-2,
) -> tuple[np.ndarray, float, float]:
  """Solves 6-DOF YAM arm IK for hand_grasp_site at fixed base_pose."""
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
    dq = J.T @ np.linalg.solve(J @ J.T + (damping**2) * np.eye(6), err)
    norm = float(np.linalg.norm(dq))
    if norm > 0.25:
      dq *= 0.25 / norm
    q = np.clip(q + dq, j_low, j_high)

  return q, pos_err, rot_err


@dataclass
class PhaseSegment:
  name: str
  duration: float
  base_target: np.ndarray
  arm_target: np.ndarray
  hand_target: np.ndarray
  wait_for_base: bool = False
  replan_stage: str = ""


@dataclass
class ShoeTidyState:
  running: bool = False
  finished: bool = False
  phase_idx: int = 0
  phase_name: str = "IDLE"
  phase_t: float = 0.0
  total_t: float = 0.0
  arm_start: np.ndarray = field(default_factory=lambda: Q_ARM_TRAVEL.copy())
  hand_start: np.ndarray = field(default_factory=lambda: HAND_OPEN.copy())
  segments: list[PhaseSegment] = field(default_factory=list)


class DragonbotShoeTidyController:
  """Plans and executes mobile navigation (body-frame holonomic Twist), flip, and shelf place."""

  def __init__(
      self,
      model: mujoco.MjModel,
      floor_shoe_xy: tuple[float, float] = DEFAULT_FLOOR_SHOE_XY,
      floor_shoe_yaw_deg: float = DEFAULT_FLOOR_SHOE_YAW_DEG,
  ) -> None:
    self.model = model
    self.floor_shoe_xy = tuple(floor_shoe_xy)
    self.floor_shoe_yaw_deg = float(floor_shoe_yaw_deg)
    self.base_ctrl = HolonomicBaseController()
    self.state = ShoeTidyState()
    self.last_cmd = DragonbotCommand()
    self.manual_base_vel = np.zeros(3, dtype=np.float64)
    self.last_ik_errors: dict[str, tuple[float, float]] = {}

    self._left_shoe_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "left_shoe_blue")
    self._right_shoe_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_shoe_blue")
    self._grasp_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
    self._shoe_qpos_adr = int(model.jnt_qposadr[
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_shoe_blue_freejoint")
    ])
    self._hand_qpos_adrs = [
        int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
        for n in HAND_JOINT_NAMES_16
    ]
    self._hand_geom_ids = {
        g for g in range(model.ngeom)
        if model.body(model.geom_bodyid[g]).name.startswith("hand_")
    }
    self._shoe_geom_ids = {
        g for g in range(model.ngeom)
        if model.geom_bodyid[g] == self._left_shoe_id and model.geom_group[g] == 3
    }

  def reset_scene(self, data: mujoco.MjData, auto_start: bool = False) -> None:
    """Resets robot to origin and flipped left shoe onto floor, settling it briefly."""
    mujoco.mj_resetData(self.model, data)
    data.qpos[0:3] = [0.0, 0.0, 0.0]
    data.qpos[3:9] = Q_ARM_TRAVEL
    data.qpos[9:25] = 0.0

    flipped_quat = _euler_zyx_to_quat(
        roll=math.pi,
        pitch=0.0,
        yaw=math.radians(self.floor_shoe_yaw_deg),
    )
    data.qpos[self._shoe_qpos_adr : self._shoe_qpos_adr + 7] = [
        self.floor_shoe_xy[0],
        self.floor_shoe_xy[1],
        SHOE_TOTAL_H + 0.002,
        *flipped_quat,
    ]
    data.ctrl[0:3] = [0.0, 0.0, 0.0]
    data.ctrl[3:9] = Q_ARM_TRAVEL
    data.ctrl[9:16] = HAND_OPEN
    mujoco.mj_forward(self.model, data)

    for _ in range(350):
      mujoco.mj_step(self.model, data)
    data.time = 0.0
    data.qvel[:] = 0.0
    mujoco.mj_forward(self.model, data)

    self.base_ctrl.reset(data.qpos[0:3])
    self.manual_base_vel = np.zeros(3, dtype=np.float64)
    self.last_cmd = DragonbotCommand(
        base_cmd_vel=np.zeros(3),
        arm_joint_targets=Q_ARM_TRAVEL.copy(),
        hand_actuator_targets=HAND_OPEN.copy(),
    )
    self.state = ShoeTidyState(
        running=False,
        finished=False,
        phase_name="IDLE",
        arm_start=data.qpos[3:9].copy(),
        hand_start=HAND_OPEN.copy(),
    )
    if auto_start:
      self.start(data)

  def _plan_pick_segments(self, data: mujoco.MjData) -> list[PhaseSegment]:
    s_com = data.xipos[self._left_shoe_id].copy()
    s_mat = data.xmat[self._left_shoe_id].reshape(3, 3).copy()

    shoe_yaw = math.atan2(float(s_mat[1, 0]), float(s_mat[0, 0]))
    r_loc = _rz(-shoe_yaw) @ s_mat
    shoe_roll = math.atan2(float(r_loc[2, 1]), float(r_loc[1, 1]))
    j6_grasp_roll = float(np.clip(-1.35 + shoe_roll, -1.65, 1.65))

    standoff_floor = 0.56
    base_pick = np.array([
        float(s_com[0]) - standoff_floor * math.cos(shoe_yaw),
        float(s_com[1]) - standoff_floor * math.sin(shoe_yaw),
        shoe_yaw,
    ])

    r_grasp = _hand_frame_rot(shoe_yaw, j6_grasp_roll, pitch_down_deg=32.0)
    dir_x = np.array([math.cos(shoe_yaw), math.sin(shoe_yaw), 0.0])
    grasp_pt = np.array([float(s_com[0]), float(s_com[1]), 0.044]) + 0.010 * dir_x
    hover_pick_pt = grasp_pt + np.array([0.0, 0.0, 0.16]) - 0.02 * dir_x

    q_seed_floor = np.array([0.0, 2.2, 1.0, 0.5, 0.0, j6_grasp_roll])
    q_hover_pick, e1, r1 = solve_yam_ik(self.model, base_pick, hover_pick_pt, r_grasp, q_seed_floor)
    q_grasp, e2, r2 = solve_yam_ik(self.model, base_pick, grasp_pt, r_grasp, q_hover_pick)

    lift_pt = np.array([float(s_com[0]), float(s_com[1]), 0.38]) - 0.04 * dir_x
    r_lift = _hand_frame_rot(shoe_yaw, j6_grasp_roll, pitch_down_deg=14.0)
    q_lift, e3, r3 = solve_yam_ik(self.model, base_pick, lift_pt, r_lift, [0.0, 1.3, 1.1, 0.0, 0.0, j6_grasp_roll])

    self.last_ik_errors = {
        "hover_pick": (e1, r1),
        "grasp_floor": (e2, r2),
        "lift": (e3, r3),
    }

    return [
        PhaseSegment("1. Drive Base to Flipped Shoe",  2.0, base_pick, Q_ARM_TRAVEL, HAND_PREGRASP, wait_for_base=True),
        PhaseSegment("2. Reach Above Flipped Shoe",    1.4, base_pick, q_hover_pick, HAND_PREGRASP),
        PhaseSegment("3. Descend to Floor Grasp",      1.4, base_pick, q_grasp,      HAND_PREGRASP),
        PhaseSegment("4. Close Aero Hand on Shoe",     1.0, base_pick, q_grasp,      HAND_GRASP),
        PhaseSegment("5. Lift Shoe Off Floor",         1.6, base_pick, q_lift,       HAND_GRASP, replan_stage="flip"),
    ]

  def _plan_flip_segment(self, data: mujoco.MjData) -> list[PhaseSegment]:
    p_h = data.site_xpos[self._grasp_site_id].copy()
    r_h = data.site_xmat[self._grasp_site_id].reshape(3, 3).copy()
    p_s = data.xpos[self._left_shoe_id].copy()
    r_s = data.xmat[self._left_shoe_id].reshape(3, 3).copy()

    r_h_to_s = r_h.T @ r_s
    p_h_to_s = r_h.T @ (p_s - p_h)

    base_cur = data.qpos[0:3].copy()
    r_shoe_flip = _rz(float(base_cur[2]))
    r_hand_flip = r_shoe_flip @ r_h_to_s.T
    shoe_flip_pos = np.array([float(p_s[0]), float(p_s[1]), UPPER_TIER_Z + 0.24])
    p_hand_flip = shoe_flip_pos - r_hand_flip @ p_h_to_s

    q_flip, e4, r4 = solve_yam_ik(
        self.model, base_cur, p_hand_flip, r_hand_flip,
        np.array([0.0, 0.9, 1.2, -0.3, 0.0, -1.35]),
    )
    self.last_ik_errors["flip_upright"] = (e4, r4)
    return [
        PhaseSegment("6. Flip Left Shoe Upright", 2.0, base_cur, q_flip, HAND_GRASP, replan_stage="place"),
    ]

  def _plan_place_segments_from_live_grasp(self, data: mujoco.MjData) -> list[PhaseSegment]:
    p_h = data.site_xpos[self._grasp_site_id].copy()
    r_h = data.site_xmat[self._grasp_site_id].reshape(3, 3).copy()
    p_s = data.xpos[self._left_shoe_id].copy()
    r_s = data.xmat[self._left_shoe_id].reshape(3, 3).copy()

    r_h_to_s = r_h.T @ r_s
    p_h_to_s = r_h.T @ (p_s - p_h)
    q_cur = data.qpos[3:9].copy()

    tgt_x, tgt_y = LEFT_SHOE_TARGET_XY
    r_shoe_shelf = np.eye(3, dtype=np.float64)
    r_hand_shelf = r_shoe_shelf @ r_h_to_s.T

    grav_z_comp = 0.032
    shoe_hover_pos = np.array([tgt_x, tgt_y, UPPER_TIER_Z + 0.24 + grav_z_comp])
    shoe_place_pos = np.array([tgt_x, tgt_y, UPPER_TIER_Z + 0.012 + grav_z_comp])
    p_hand_hover = shoe_hover_pos - r_hand_shelf @ p_h_to_s
    p_hand_place = shoe_place_pos - r_hand_shelf @ p_h_to_s

    # Align holonomic base behind target hand XY, then compensate any wrist-limit IK XY offset
    base_shelf = np.array([float(p_hand_place[0]) - 0.50, float(p_hand_place[1]), 0.0])
    q_hover_shelf, e5, r5 = solve_yam_ik(self.model, base_shelf, p_hand_hover, r_hand_shelf, q_cur)
    q_place_shelf, e6, r6 = solve_yam_ik(self.model, base_shelf, p_hand_place, r_hand_shelf, q_hover_shelf)

    # Exact whole-body holonomic base compensation: translate (base_x, base_y) so achieved shoe XY == target XY
    d_fk = mujoco.MjData(self.model)
    d_fk.qpos[0:3] = base_shelf
    d_fk.qpos[3:9] = q_place_shelf
    mujoco.mj_forward(self.model, d_fk)
    p_h_ach = d_fk.site_xpos[self._grasp_site_id].copy()
    r_h_ach = d_fk.site_xmat[self._grasp_site_id].reshape(3, 3).copy()
    p_shoe_ach = p_h_ach + r_h_ach @ p_h_to_s
    xy_comp = np.array([tgt_x, tgt_y]) - p_shoe_ach[:2]
    # Keep base safely clear of shelf front edge (x <= 0.96 m)
    base_shelf[0] = min(0.96, float(base_shelf[0] + xy_comp[0]))
    base_shelf[1] = float(base_shelf[1] + xy_comp[1])
    base_shelf_approach = np.array([float(base_shelf[0]) - 0.22, float(base_shelf[1]) + 0.02, 0.0])

    p_hand_lift_clear = p_h_ach + np.array([xy_comp[0], xy_comp[1] + 0.06, 0.14])
    q_lift_clear, e7, r7 = solve_yam_ik(self.model, base_shelf, p_hand_lift_clear, r_hand_shelf, q_hover_shelf)

    self.last_ik_errors.update({
        "hover_shelf": (e5, r5),
        "place_shelf": (e6, r6),
        "retreat": (e7, r7),
    })

    return [
        PhaseSegment("7. Drive Base to Shoe Shelf",    2.2, base_shelf_approach, q_hover_shelf, HAND_GRASP, wait_for_base=True),
        PhaseSegment("8. Align Over Target Slot",      1.4, base_shelf,          q_hover_shelf, HAND_GRASP, wait_for_base=True),
        PhaseSegment("9. Lower Shoe Next to Pair",     1.6, base_shelf,          q_place_shelf, HAND_GRASP),
        PhaseSegment("10. Release Aero Hand",          1.0, base_shelf,          q_place_shelf, HAND_OPEN),
        PhaseSegment("11. Vertical Retreat Clear",     1.2, base_shelf,          q_lift_clear,  HAND_OPEN),
        PhaseSegment("12. Back Out & Park Ready",      1.8, base_shelf_approach, Q_ARM_TRAVEL,  HAND_OPEN, wait_for_base=True),
    ]

  def start(self, data: mujoco.MjData) -> None:
    self.manual_base_vel = np.zeros(3, dtype=np.float64)
    self.base_ctrl.reset(data.qpos[0:3])
    segs = self._plan_pick_segments(data)
    self.state = ShoeTidyState(
        running=True,
        finished=False,
        phase_idx=0,
        phase_name=segs[0].name,
        phase_t=0.0,
        total_t=0.0,
        arm_start=data.ctrl[3:9].copy(),
        hand_start=data.ctrl[9:16].copy(),
        segments=segs,
    )

  def set_manual_base_vel(self, vx: float, vy: float, wz: float) -> None:
    """Sets manual body-frame holonomic Twist (active when autonomous sequence is idle)."""
    self.manual_base_vel = np.array([vx, vy, wz], dtype=np.float64)

  def step_control(self, data: mujoco.MjData) -> DragonbotCommand:
    """Computes body-frame holonomic base Twist + arm + hand targets and applies to data.ctrl."""
    dt = self.model.opt.timestep
    st = self.state

    if not st.running or not st.segments:
      # Manual holonomic jog mode (mirrors /spacemouse/cmd_vel)
      pose_cmd, vel_body = self.base_ctrl.step_velocity(self.manual_base_vel, dt)
      data.ctrl[0:3] = pose_cmd
      self.last_cmd = DragonbotCommand(
          base_cmd_vel=vel_body,
          arm_joint_targets=data.ctrl[3:9].copy(),
          hand_actuator_targets=data.ctrl[9:16].copy(),
      )
      return self.last_cmd

    seg = st.segments[st.phase_idx]
    st.phase_t += dt
    st.total_t += dt

    # 1. Holonomic body-frame velocity controller for base (velocity & accel limited!)
    pose_cmd, vel_body = self.base_ctrl.step_toward_pose(seg.base_target, data.qpos[0:3], dt)
    data.ctrl[0:3] = pose_cmd

    # 2. Smooth cosine ramp for YAM arm & Aero Hand actuators
    u = min(1.0, st.phase_t / max(seg.duration, 1e-6))
    s = 0.5 * (1.0 - math.cos(math.pi * u))
    arm_cmd = st.arm_start + s * (seg.arm_target - st.arm_start)
    hand_cmd = st.hand_start + s * (seg.hand_target - st.hand_start)
    data.ctrl[3:9] = arm_cmd
    data.ctrl[9:16] = hand_cmd

    self.last_cmd = DragonbotCommand(
        base_cmd_vel=vel_body,
        arm_joint_targets=arm_cmd.copy(),
        hand_actuator_targets=hand_cmd.copy(),
    )

    # Check phase completion (wait for velocity-limited base convergence on transit segments)
    base_xy_err = float(np.linalg.norm(data.qpos[0:2] - seg.base_target[:2]))
    base_th_err = abs(_wrap_angle(float(data.qpos[2]) - float(seg.base_target[2])))
    base_settled = (not seg.wait_for_base) or (base_xy_err < 0.004 and base_th_err < 0.008)

    if st.phase_t >= seg.duration and (base_settled or st.phase_t >= seg.duration + 4.0):
      st.arm_start = seg.arm_target.copy()
      st.hand_start = seg.hand_target.copy()

      if seg.replan_stage == "flip":
        st.segments.extend(self._plan_flip_segment(data))
      elif seg.replan_stage == "place":
        st.segments.extend(self._plan_place_segments_from_live_grasp(data))

      st.phase_idx += 1
      st.phase_t = 0.0
      if st.phase_idx >= len(st.segments):
        st.running = False
        st.finished = True
        st.phase_name = "DONE"
      else:
        st.phase_name = st.segments[st.phase_idx].name

    return self.last_cmd

  def measure_status(self, data: mujoco.MjData) -> dict:
    s_pos = data.xpos[self._left_shoe_id].copy()
    s_mat = data.xmat[self._left_shoe_id].reshape(3, 3)
    r_pos = data.xpos[self._right_shoe_id].copy()

    target_xy = np.array(LEFT_SHOE_TARGET_XY)
    xy_err = float(np.linalg.norm(s_pos[:2] - target_xy))
    pair_dist = float(np.linalg.norm(s_pos[:2] - r_pos[:2]))
    z_m = float(s_pos[2])
    upright_cos = float(s_mat[2, 2])
    heading_cos = float(s_mat[0, 0])

    hand_contacts = 0
    for c in range(data.ncon):
      g1, g2 = int(data.contact[c].geom1), int(data.contact[c].geom2)
      if (g1 in self._shoe_geom_ids and g2 in self._hand_geom_ids) or (
          g2 in self._shoe_geom_ids and g1 in self._hand_geom_ids
      ):
        hand_contacts += 1

    return {
        "phase": self.state.phase_name,
        "running": self.state.running,
        "finished": self.state.finished,
        "shoe_pos": s_pos,
        "xy_err_m": xy_err,
        "pair_dist_m": pair_dist,
        "z_m": z_m,
        "upright_cos": upright_cos,
        "heading_cos": heading_cos,
        "hand_contacts": hand_contacts,
        "base_pose": data.qpos[0:3].copy(),
        "base_cmd_vel": self.last_cmd.base_cmd_vel.copy(),
    }
