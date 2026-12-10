"""Calibrated Aero Hand Open contact, return-spring current, and bridge-latch physics model.

Grounded directly in:
  - `logs/tier0/hand_calib/hand_sweep_empty_v2.json` (empty return-spring curves)
  - `logs/tier0/bottle_test/bottle_side_grasp10_result.json` (520 g bare-tip slip)
  - `logs/tier0/shoe_test/shoe_collar_grasp1_result.json` & `grasp2_result.json` (2096 mA rigid heel latch)
  - `ros2/src/dragonbot_teleop/dragonbot_teleop/dragonbot_mac_bridge.py` (0.8s / 0.35s latch debounce)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import mujoco
import numpy as np

from manipulation.api import (
    EmptyCurrentModel,
    HAND_OPEN_SLIDERS,
    THUMB_ABD_MAX_SLIDER,
    THUMB_ABD_MIN_SLIDER,
    clamp_hand_sliders,
    find_hand_actuator_ids,
    load_aero_hand_calib,
    load_empty_current_model,
)

# MuJoCo right_hand_wrist.xml actuator order (V0.2: 9..15, V0.3: 11..17):
#   [0:index, 1:middle, 2:ring, 3:pinky, 4:thumb_cmc_abd, 5:th1_cmc, 6:th2_mcp_ip]
# Calibrated 2026-12-10 via multi-view Option A render-and-compare on physical DragonBot V0.3
# (`config/aero_hand_calib.json`, `logs/aero_hand_calib/session_v03/`):
#   - 4-finger RMS dropped 21-24 deg -> 2.25-3.30 deg (distal_spring ~9.5 kN/m, mcp_spring ~5-14 N/m)
#   - thumb_flex RMS dropped 20.6 deg -> 6.8 deg (pixel-locked 45/65/85% side-profile)
_DEFAULT_HAND_OPEN_CTRL_MJ = np.array(
    [0.107470, 0.112386, 0.110820, 0.113282, 0.000000, 0.038356, 0.111858], dtype=np.float64
)
_DEFAULT_HAND_CLOSED_CTRL_MJ = np.array(
    [0.066636, 0.067067, 0.064546, 0.065556, 1.745300, 0.024500, 0.086062], dtype=np.float64
)


def _load_ctrl_bounds_mj() -> tuple[np.ndarray, np.ndarray]:
  cfg = load_aero_hand_calib()
  if cfg and len(cfg.get("hand_open_ctrl_mj", [])) == 7 and len(cfg.get("hand_closed_ctrl_mj", [])) == 7:
    return (
        np.asarray(cfg["hand_open_ctrl_mj"], dtype=np.float64),
        np.asarray(cfg["hand_closed_ctrl_mj"], dtype=np.float64),
    )
  return _DEFAULT_HAND_OPEN_CTRL_MJ.copy(), _DEFAULT_HAND_CLOSED_CTRL_MJ.copy()


HAND_OPEN_CTRL_MJ, HAND_CLOSED_CTRL_MJ = _load_ctrl_bounds_mj()

# Conversion from physical actuator index [0:th_abd, 1:th_cmc, 2:th_mcp_ip, 3:idx, 4:mid, 5:rng, 6:pnk]
# to MuJoCo actuator index offset within hand actuator array:
PHYS7_TO_MJ7 = [4, 5, 6, 0, 1, 2, 3]
MJ7_TO_PHYS7 = [3, 4, 5, 6, 0, 1, 2]

# Empirical MuJoCo empty-air unilateral tendon pull force (N) vs physical actuation angle (deg),
# probed 2026-12-10 on calibrated `right_hand_wrist.xml` springs (`forcelimited="true" forcerange="-115 0"`):
_MJ_EMPTY_FORCE_KNOTS_X = [
    np.array([0.0, 100.0]),                                    # thumb_abd (Nm)
    np.array([0.0, 35.0]),                                     # thumb_cmc (N)
    np.array([0.0, 19.7, 40.8, 75.0, 108.8, 140.5, 162.4, 240.0]),  # thumb_mcp_ip (N)
    np.array([0.0, 40.4, 69.0, 97.9, 156.7, 196.3, 270.0]),    # index (N)
    np.array([0.0, 28.5, 60.8, 81.5, 152.2, 196.4, 270.0]),    # middle (N)
    np.array([0.0, 33.1, 65.9, 101.5, 165.8, 210.3, 270.0]),   # ring (N)
    np.array([0.0, 33.3, 67.4, 106.8, 171.2, 216.8, 270.0]),   # pinky (N)
]
_MJ_EMPTY_FORCE_KNOTS_Y = [
    np.array([0.05, 0.05]),
    np.array([0.0, 8.0]),
    np.array([0.0, 0.0, 16.2, 15.8, 14.1, 14.9, 16.4, 19.0]),
    np.array([0.0, 0.7, 0.6, 29.5, 27.2, 27.5, 31.0]),
    np.array([0.0, 0.8, 0.5, 34.2, 28.8, 28.8, 32.0]),
    np.array([0.0, 0.7, 0.6, 26.8, 26.0, 25.6, 29.0]),
    np.array([0.0, 0.9, 0.7, 26.6, 27.3, 26.6, 30.0]),
]

# Feetech HLS3606M contact force -> current gain (mA per N of net tendon tension; Nm for thumb_abd)
# Calibrated from: stall torque ~0.6 Nm @ 3600 mA, spool radius ~7 mm -> ~42-48 mA/N tendon force.
# Check: 520g PET bottle (5.1 N) with bare mu=0.35 needs ~14.6 N normal force (~3.65 N/finger -> ~23 N net tendon
# -> ~1035 mA net + ~850 mA spring = ~1885 mA total, so 1500 mA latch caps normal force below 520g lift!).
K_MA_PER_UNIT_PHYS7 = np.array([2800.0, 46.0, 44.0, 46.0, 46.0, 46.0, 46.0], dtype=np.float64)

# Hardware stall ceiling (Feetech HLS3606M peak ~4500 mA)
MAX_STALL_MA = 4500.0


@dataclass(frozen=True)
class HardwareRegime:
  """One cell of the 2x2 hardware-realism ablation matrix."""

  name: str
  tip_friction_slide: float
  tip_friction_spin: float
  tip_friction_roll: float
  i_latch_ma: float
  hard_latch_ma: float
  sustain_s: float
  hard_sustain_s: float
  allow_torque_limit: bool
  thermal_latch_c: float = 48.0


HARDWARE_REGIMES: dict[str, HardwareRegime] = {
    "bare_1500": HardwareRegime(
        name="bare_1500",
        tip_friction_slide=0.35,
        tip_friction_spin=0.005,
        tip_friction_roll=0.0005,
        i_latch_ma=1500.0,
        hard_latch_ma=4500.0,
        sustain_s=0.80,
        hard_sustain_s=0.35,
        allow_torque_limit=False,
    ),
    "bare_2300": HardwareRegime(
        name="bare_2300",
        tip_friction_slide=0.35,
        tip_friction_spin=0.005,
        tip_friction_roll=0.0005,
        i_latch_ma=2300.0,
        hard_latch_ma=4500.0,
        sustain_s=0.80,
        hard_sustain_s=0.35,
        allow_torque_limit=True,
    ),
    "silicone_1500": HardwareRegime(
        name="silicone_1500",
        tip_friction_slide=0.85,
        tip_friction_spin=0.015,
        tip_friction_roll=0.0015,
        i_latch_ma=1500.0,
        hard_latch_ma=4500.0,
        sustain_s=0.80,
        hard_sustain_s=0.35,
        allow_torque_limit=False,
    ),
    "silicone_2300": HardwareRegime(
        name="silicone_2300",
        tip_friction_slide=0.85,
        tip_friction_spin=0.015,
        tip_friction_roll=0.0015,
        i_latch_ma=2300.0,
        hard_latch_ma=4500.0,
        sustain_s=0.80,
        hard_sustain_s=0.35,
        allow_torque_limit=True,
    ),
}


def sliders_to_mj_hand_ctrl(sliders: np.ndarray | list[float]) -> np.ndarray:
  """Maps 6 safe sliders [thumb_abd, thumb_flex, idx, mid, rng, pnk] -> 7 MuJoCo hand ctrls.

  Strictly enforces thumb_abd in [0.105, 0.74] and thumb_cmc_flex <= 15 deg (s_cmc <= 0.27).
  """
  s = clamp_hand_sliders(sliders)
  ctrl = HAND_OPEN_CTRL_MJ.copy()
  # [0:idx, 1:mid, 2:rng, 3:pnk, 4:th_abd, 5:th1_cmc, 6:th2_mcp_ip]
  ctrl[0] = HAND_OPEN_CTRL_MJ[0] + s[2] * (HAND_CLOSED_CTRL_MJ[0] - HAND_OPEN_CTRL_MJ[0])
  ctrl[1] = HAND_OPEN_CTRL_MJ[1] + s[3] * (HAND_CLOSED_CTRL_MJ[1] - HAND_OPEN_CTRL_MJ[1])
  ctrl[2] = HAND_OPEN_CTRL_MJ[2] + s[4] * (HAND_CLOSED_CTRL_MJ[2] - HAND_OPEN_CTRL_MJ[2])
  ctrl[3] = HAND_OPEN_CTRL_MJ[3] + s[5] * (HAND_CLOSED_CTRL_MJ[3] - HAND_OPEN_CTRL_MJ[3])
  ctrl[4] = HAND_OPEN_CTRL_MJ[4] + s[0] * (HAND_CLOSED_CTRL_MJ[4] - HAND_OPEN_CTRL_MJ[4])
  # Cap thumb_cmc_flex <= 15 deg (~0.27 of full 55-deg tendon stroke)
  s_cmc = min(float(s[1]) * 0.27, 0.27)
  ctrl[5] = HAND_OPEN_CTRL_MJ[5] + s_cmc * (HAND_CLOSED_CTRL_MJ[5] - HAND_OPEN_CTRL_MJ[5])
  ctrl[6] = HAND_OPEN_CTRL_MJ[6] + s[1] * (HAND_CLOSED_CTRL_MJ[6] - HAND_OPEN_CTRL_MJ[6])
  return ctrl


def configure_hand_contacts(
    model: mujoco.MjModel,
    regime: HardwareRegime,
    friction_jitter: float = 0.0,
) -> None:
  """Applies realistic fingertip/phalanx friction, condim=4, and compliant solref to Aero Hand geoms."""
  mu_slide = float(np.clip(regime.tip_friction_slide + friction_jitter, 0.22, 1.05))
  mu_spin = regime.tip_friction_spin
  mu_roll = regime.tip_friction_roll

  for g in range(model.ngeom):
    bname = model.body(model.geom_bodyid[g]).name or ""
    if not bname.startswith("hand_"):
      continue
    if model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0:
      continue
    model.geom_condim[g] = 4
    # Palm gets slightly lower friction than fingertip pads (bare plastic palm)
    if bname == "hand_palm":
      model.geom_friction[g] = [min(mu_slide, 0.42), 0.005, 0.0005]
    else:
      model.geom_friction[g] = [mu_slide, mu_spin, mu_roll]
    model.geom_solref[g] = [0.015, 1.0]
    model.geom_solimp[g] = [0.90, 0.99, 0.001, 0.5, 2.0]

  # Enable force limiting on all 7 hand actuators (V0.2: 9..15, V0.3: 11..17) so stall / torque limits take physical effect!
  hand_act_ids = find_hand_actuator_ids(model)
  for local_i, mj_idx in enumerate(hand_act_ids):
    model.actuator_forcelimited[int(mj_idx)] = 1
    if local_i == 4:
      # thumb_abd joint actuator (Nm)
      model.actuator_forcerange[int(mj_idx)] = [-1.5, 1.5]
    else:
      # Unilateral tendon pull only (strings pull negatively to flex; slack = 0 N, never push)
      model.actuator_forcerange[int(mj_idx)] = [-115.0, 0.0]


class AeroHandSimModel:
  """Simulates realistic 7-actuator Aero Hand telemetry, torque limiting, and bridge latch."""

  def __init__(
      self,
      regime: HardwareRegime,
      empty_model: Optional[EmptyCurrentModel] = None,
      rng: Optional[np.random.Generator] = None,
      hand_act_ids: Optional[np.ndarray] = None,
  ) -> None:
    self.regime = regime
    self.empty_model = empty_model or load_empty_current_model()
    self.rng = rng or np.random.default_rng(0)
    self._hand_act_ids = (
        np.asarray(hand_act_ids, dtype=np.int32).reshape(7)
        if hand_act_ids is not None
        else np.arange(9, 16, dtype=np.int32)
    )
    self.reset()

  def reset(self) -> None:
    self.latched: bool = False
    self.latch_reason: str = ""
    self._over_soft_s: float = 0.0
    self._over_hard_s: float = 0.0
    self.temps_c: np.ndarray = np.full(7, 28.0, dtype=np.float64)
    self.last_actuations_deg: np.ndarray = np.zeros(7, dtype=np.float64)
    self.last_currents_ma: np.ndarray = np.zeros(7, dtype=np.float64)
    self.last_net_contact_ma: np.ndarray = np.zeros(7, dtype=np.float64)
    self.peak_sustained_ma: float = 0.0
    self.peak_total_ma: float = 0.0
    self.peak_net_ma: float = 0.0
    self._ema_ma: np.ndarray = np.zeros(7, dtype=np.float64)

  @staticmethod
  def read_actuations_deg(data: mujoco.MjData) -> np.ndarray:
    """Computes physical 7-actuator angles (deg) matching AeroHand telemetry order.

    Order: [thumb_abd, thumb_cmc, thumb_mcp_ip, index, middle, ring, pinky].
    """
    q_deg = np.rad2deg(data.qpos[9:25])
    # dragonbot.xml hand joint order (qpos[9:25]):
    #   0..2: index (mcp, pip, dip)
    #   3..5: middle
    #   6..8: ring
    #   9..11: pinky
    #   12: thumb_cmc_abd, 13: thumb_cmc_flex, 14: thumb_mcp, 15: thumb_ip
    idx_sum = float(np.sum(q_deg[0:3])) * 0.90
    mid_sum = float(np.sum(q_deg[3:6])) * 0.90
    rng_sum = float(np.sum(q_deg[6:9])) * 0.90
    pnk_sum = float(np.sum(q_deg[9:12])) * 0.90
    th_abd = float(q_deg[12])
    # Real JointsToActuationsModel couples ~0.275*thumb_abd into act[1] (thumb_cmc)
    th_cmc = 0.275 * th_abd + float(q_deg[13]) * 0.90
    th_mcp_ip = 0.275 * th_abd + (float(q_deg[14]) + float(q_deg[15])) * 0.96
    return np.array([th_abd, th_cmc, th_mcp_ip, idx_sum, mid_sum, rng_sum, pnk_sum], dtype=np.float64)

  @staticmethod
  def predict_mj_empty_force(actuations_deg: np.ndarray) -> np.ndarray:
    out = np.zeros(7, dtype=np.float64)
    for i in range(7):
      out[i] = float(np.interp(actuations_deg[i], _MJ_EMPTY_FORCE_KNOTS_X[i], _MJ_EMPTY_FORCE_KNOTS_Y[i]))
    return out

  def apply_torque_limits(
      self,
      model: mujoco.MjModel,
      actuations_deg: np.ndarray,
      requested_limit_ma: Optional[np.ndarray],
  ) -> None:
    """Enforces per-actuator torque/current limit on MuJoCo hand actuators [9..15].

    In `allow_torque_limit=False` (current 1500 mA bridge), hardware runs raw position servo
    up to stall (~4500 mA) — reproducing rigid contact spikes (>2000 mA) & bridge latches.
    In `allow_torque_limit=True` (upgraded 2300 mA torque-limited bridge), policy-commanded
    `hand_torque_limit_ma` physically limits Feetech Goal Torque / Current cleanly!
    """
    i_empty = self.empty_model.predict_empty_ma(actuations_deg)
    f_empty = self.predict_mj_empty_force(actuations_deg)

    if self.regime.allow_torque_limit and requested_limit_ma is not None:
      lim_ma = np.clip(np.asarray(requested_limit_ma, dtype=np.float64).reshape(7), 450.0, self.regime.i_latch_ma - 50.0)
    else:
      lim_ma = np.full(7, MAX_STALL_MA, dtype=np.float64)

    hand_ids = find_hand_actuator_ids(model)
    self._hand_act_ids = hand_ids
    for phys_i in range(7):
      mj_idx = int(hand_ids[PHYS7_TO_MJ7[phys_i]])
      # Net current headroom above empty return spring
      headroom_ma = max(80.0, float(lim_ma[phys_i] - i_empty[phys_i]))
      f_contact_cap = headroom_ma / float(K_MA_PER_UNIT_PHYS7[phys_i])
      f_total_cap = float(f_empty[phys_i]) + f_contact_cap
      if phys_i == 0:
        # thumb_abd joint actuator (symmetric Nm)
        model.actuator_forcerange[mj_idx] = [-f_total_cap, f_total_cap]
      else:
        # Tendon pulls negatively to flex
        model.actuator_forcerange[mj_idx] = [-f_total_cap, 25.0]

  def update_after_step(self, data: mujoco.MjData, dt_s: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, bool]:
    """Computes simulated currents, updates thermal & bridge debounce latch state."""
    act_deg = self.read_actuations_deg(data)
    f_mj = data.actuator_force[self._hand_act_ids]
    # Reorder MuJoCo [idx, mid, rng, pnk, th_abd, th_cmc, th_mcp_ip] -> physical 7 order
    f_phys = np.array([f_mj[i] for i in PHYS7_TO_MJ7], dtype=np.float64)

    i_empty = self.empty_model.predict_empty_ma(act_deg)
    f_empty = self.predict_mj_empty_force(act_deg)

    # Flexing tendon forces are negative in MuJoCo; thumb_abd is signed torque
    f_load = np.abs(f_phys)
    f_contact = np.maximum(0.0, f_load - f_empty)

    # Add realistic small Feetech ADC quantization/ripple (~13 mA)
    noise = self.rng.normal(0.0, 12.0, size=7)
    i_abs = np.clip(i_empty + K_MA_PER_UNIT_PHYS7 * f_contact + noise, 0.0, MAX_STALL_MA)

    # Match real sign convention: thumb_abd & thumb_mcp_ip report negative when loaded, fingers positive
    signs = np.array([-1.0, 1.0, -1.0, 1.0, 1.0, 1.0, 1.0], dtype=np.float64)
    i_signed = signs * i_abs
    net_contact = np.maximum(0.0, i_abs - i_empty)

    # Update thermal state (Feetech HLS3606M slow thermal rise)
    heat_rate = (i_abs / 2200.0) ** 2 * 0.45  # ~0.45 C/s at 2200 mA
    cool_rate = (self.temps_c - 28.0) * 0.03
    self.temps_c = np.clip(self.temps_c + (heat_rate - cool_rate) * dt_s, 27.0, 70.0)

    # Update bridge debounce latch (exact replica of dragonbot_mac_bridge.py)
    peak_ma = float(np.max(i_abs))
    self.peak_total_ma = max(self.peak_total_ma, peak_ma)
    self.peak_net_ma = max(self.peak_net_ma, float(np.max(net_contact)))
    alpha = min(1.0, dt_s / 0.25)
    self._ema_ma = (1.0 - alpha) * self._ema_ma + alpha * i_abs
    self.peak_sustained_ma = max(self.peak_sustained_ma, float(np.max(self._ema_ma)))

    if not self.latched:
      if peak_ma > self.regime.i_latch_ma:
        self._over_soft_s += dt_s
      else:
        self._over_soft_s = 0.0

      if peak_ma > self.regime.hard_latch_ma:
        self._over_hard_s += dt_s
      else:
        self._over_hard_s = 0.0

      if self._over_soft_s >= self.regime.sustain_s:
        self.latched = True
        self.latch_reason = f"sustained_overcurrent ({peak_ma:.0f} mA > {self.regime.i_latch_ma:.0f} mA for {self.regime.sustain_s:.2f}s)"
      elif self._over_hard_s >= self.regime.hard_sustain_s:
        self.latched = True
        self.latch_reason = f"hard_overcurrent ({peak_ma:.0f} mA > {self.regime.hard_latch_ma:.0f} mA for {self.regime.hard_sustain_s:.2f}s)"
      elif float(np.max(self.temps_c)) >= self.regime.thermal_latch_c:
        self.latched = True
        self.latch_reason = f"thermal_guard ({float(np.max(self.temps_c)):.1f} C >= {self.regime.thermal_latch_c:.0f} C)"

    self.last_actuations_deg = act_deg
    self.last_currents_ma = i_signed
    self.last_net_contact_ma = net_contact
    return act_deg, i_signed, net_contact, self.latched
