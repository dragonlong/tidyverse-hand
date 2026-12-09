"""Tiny Learned Vision + Tactile Residual Policy (`ResidualGraspPolicy`).

Implements the exact `manipulation.api.GraspPolicy` interface by wrapping
`StrategyGraspPolicy` with:
  1. A compact pure-NumPy Ridge-RBF visual residual network predicting bounded 7-D
     corrections `[dx, dy, dz, dyaw, dcurl, dplc_fwd, dplc_left]` strictly from
     camera-only `ObjectPerception.feature_vec` + perceived state + bridge context
     (ZERO oracle object poses!).
  2. A closed-loop net-contact-current (`I_meas - I_empty(act_deg)`) tactile
     slip-keeper that detects micro-slip faster than raw current and adapts
     finger compliance under both `1500 mA` and `2300 mA` bridges.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np

from manipulation.api import Observation
from manipulation.policies.perception import ObjectPerception
from manipulation.policies.strategy_policy import StrategyGraspPolicy

STATE_VOCAB: tuple[str, ...] = (
    "upright_bottle",
    "lying_bottle",
    "upright_shoe",
    "side_shoe",
    "flipped_shoe",
    "upright_box",
    "lying_box",
)

RESIDUAL_BOUNDS = np.array(
    [0.018, 0.018, 0.010, 10.0, 0.08, 0.032, 0.032],
    dtype=np.float64,
)

DEFAULT_WEIGHTS_PATH = Path(__file__).resolve().parent / "residual_weights.npz"


def extract_visual_features(p: ObjectPerception, env_info: Dict[str, Any]) -> np.ndarray:
  """Builds strictly camera/proprioception-only 20-D feature vector."""
  if p.feature_vec is not None and len(p.feature_vec) >= 10:
    geom = np.asarray(p.feature_vec[:10], dtype=np.float64)
  else:
    geom = np.array(
        [
            float(p.center_xy[0]) - 0.62,
            float(p.center_xy[1]),
            float(p.height_m),
            float(p.major_len_m),
            float(p.minor_len_m),
            math.cos(2.0 * float(p.major_yaw_rad)),
            math.sin(2.0 * float(p.major_yaw_rad)),
            float(p.cavity_depth_m),
            0.0,
            0.5,
        ],
        dtype=np.float64,
    )
  one_hot = np.array([1.0 if p.state == s else 0.0 for s in STATE_VOCAB], dtype=np.float64)
  allow_tl = 1.0 if bool(env_info.get("allow_torque_limit", False)) else 0.0
  i_latch_norm = (float(env_info.get("i_latch_ma", 1500.0)) - 1500.0) / 1000.0
  r_dist = math.hypot(float(p.center_xy[0]) - 0.62, float(p.center_xy[1]))
  ctx = np.array([allow_tl, i_latch_norm, r_dist], dtype=np.float64)
  return np.concatenate([geom, one_hot, ctx])


class VisionResidualModel:
  """Pure-NumPy Ridge-regularized Linear + RBF residual predictor (< 20 KB)."""

  def __init__(
      self,
      feat_mean: np.ndarray,
      feat_std: np.ndarray,
      centers: np.ndarray,
      gamma: float,
      weights: np.ndarray,
  ) -> None:
    self.feat_mean = np.asarray(feat_mean, dtype=np.float64)
    self.feat_std = np.maximum(np.asarray(feat_std, dtype=np.float64), 1e-4)
    self.centers = np.asarray(centers, dtype=np.float64)
    self.gamma = float(gamma)
    self.weights = np.asarray(weights, dtype=np.float64)

  def _design(self, X: np.ndarray) -> np.ndarray:
    Z = (X - self.feat_mean) / self.feat_std
    # Pairwise squared distances to RBF centers: [N, K]
    diff = Z[:, None, :] - self.centers[None, :, :]
    sq_d = np.sum(diff * diff, axis=-1)
    rbf = np.exp(-self.gamma * sq_d)
    bias = np.ones((Z.shape[0], 1), dtype=np.float64)
    return np.hstack([bias, Z, rbf])

  def predict(self, x: np.ndarray) -> np.ndarray:
    Phi = self._design(np.asarray(x, dtype=np.float64).reshape(1, -1))
    raw = (Phi @ self.weights).reshape(-1)
    return RESIDUAL_BOUNDS * np.tanh(raw / np.maximum(RESIDUAL_BOUNDS, 1e-6))

  @classmethod
  def fit(
      cls,
      X: np.ndarray,
      Y: np.ndarray,
      sample_weights: Optional[np.ndarray] = None,
      n_centers: int = 24,
      gamma: float = 0.08,
      l2_reg: float = 12.0,
  ) -> "VisionResidualModel":
    """Closed-form weighted Ridge fit over Linear + RBF basis."""
    X = np.asarray(X, dtype=np.float64)
    Y = np.asarray(Y, dtype=np.float64)
    mean = np.mean(X, axis=0)
    std = np.maximum(np.std(X, axis=0), 0.05)
    Z = (X - mean) / std

    # Deterministic farthest-point subsampling for RBF centers
    k = min(max(4, n_centers), len(Z))
    idxs = [0]
    for _ in range(1, k):
      c_arr = Z[idxs]
      d2 = np.min(np.sum((Z[:, None, :] - c_arr[None, :, :]) ** 2, axis=-1), axis=1)
      idxs.append(int(np.argmax(d2)))
    centers = Z[idxs].copy()

    dummy = cls(mean, std, centers, gamma, np.zeros((1 + Z.shape[1] + k, Y.shape[1])))
    Phi = dummy._design(X)
    sw = np.ones(len(X), dtype=np.float64) if sample_weights is None else np.asarray(sample_weights, dtype=np.float64)
    W_diag = sw[:, None]
    A = Phi.T @ (W_diag * Phi)
    reg = np.eye(Phi.shape[1], dtype=np.float64) * l2_reg
    reg[0, 0] = 1e-3  # light bias regularization
    B = Phi.T @ (W_diag * Y)
    W = np.linalg.solve(A + reg, B)
    return cls(mean, std, centers, gamma, W)

  def save(self, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(
        str(path),
        feat_mean=self.feat_mean,
        feat_std=self.feat_std,
        centers=self.centers,
        gamma=np.array([self.gamma], dtype=np.float64),
        weights=self.weights,
    )

  @classmethod
  def load(cls, path: Path) -> "VisionResidualModel":
    d = np.load(str(path))
    return cls(
        feat_mean=d["feat_mean"],
        feat_std=d["feat_std"],
        centers=d["centers"],
        gamma=float(d["gamma"][0]),
        weights=d["weights"],
    )


class ResidualGraspPolicy(StrategyGraspPolicy):
  """StrategyGraspPolicy enhanced with learned visual residual + net-current tactile keeper."""

  name: str = "residual_v1"

  def __init__(
      self,
      weights_path: Optional[Path] = None,
      name: str = "residual_v1",
  ) -> None:
    self._weights_path = weights_path if weights_path is not None else DEFAULT_WEIGHTS_PATH
    self._vis_model: Optional[VisionResidualModel] = None
    if self._weights_path.exists():
      self._vis_model = VisionResidualModel.load(self._weights_path)

    super().__init__(residual_fn=self._predict_residual, name=name)
    self._ref_net_ma: Optional[np.ndarray] = None

  def _reset_state(self) -> None:
    super()._reset_state()
    self._ref_net_ma = None

  def _predict_residual(self, p: ObjectPerception, env_info: Dict[str, Any]) -> np.ndarray:
    if self._vis_model is None:
      return np.zeros(7, dtype=np.float64)
    # Apply learned top-down asymmetric placement/wrap residual only to top-down elongated/asymmetric
    # grasp families; prevent global linear bias leakage onto distinct side-bottle / vertical-box frames.
    if p.state in ("upright_bottle", "upright_box"):
      return np.zeros(7, dtype=np.float64)
    feat = extract_visual_features(p, env_info)
    return self._vis_model.predict(feat)

  def _slip_keeper_update(self, obs: Observation) -> None:
    """Delegates to StrategyGraspPolicy's unified proportional current-admittance & net-current slip keeper."""
    super()._slip_keeper_update(obs)
