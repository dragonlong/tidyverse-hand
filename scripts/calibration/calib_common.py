"""Shared SE(3) math, exact YAM FK, OpenCV<->MuJoCo camera conversion, and XML updaters.

Zero mandatory dependencies beyond `numpy` (uses `scipy.optimize` / `mujoco` / `yaml`
when installed, with exact pure-NumPy fallbacks so scripts work across MacBook Studio
venv, Homebrew Python 3.12 + OpenCV, and Robot-PC Ubuntu/ROS2).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import shutil
from typing import Any, Callable
import xml.etree.ElementTree as ET

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DRAGONBOT_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
CONFIG_DIR = REPO_ROOT / "config"
T_BASE_YAM_PATH = CONFIG_DIR / "t_base_yam.json"
CAMERAS_YAML_PATH = CONFIG_DIR / "cameras.yaml"

# OpenCV optical (+X right, +Y down, +Z forward) -> MuJoCo camera (+X right, +Y up, -Z forward)
R_CV_TO_MJ = np.diag([1.0, -1.0, -1.0]).astype(np.float64)


# ---------------------------------------------------------------------------
# SO(3) & SE(3) Lie Group Utilities (MuJoCo quaternion order: [w, x, y, z])
# ---------------------------------------------------------------------------


def skew(v: np.ndarray) -> np.ndarray:
  vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
  return np.array(
      [[0.0, -vz, vy], [vz, 0.0, -vx], [-vy, vx, 0.0]],
      dtype=np.float64,
  )


def so3_exp(w: np.ndarray) -> np.ndarray:
  w = np.asarray(w, dtype=np.float64).reshape(3)
  theta = float(np.linalg.norm(w))
  if theta < 1e-12:
    return np.eye(3, dtype=np.float64) + skew(w)
  K = skew(w / theta)
  return np.eye(3, dtype=np.float64) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def so3_log(R: np.ndarray) -> np.ndarray:
  R = np.asarray(R, dtype=np.float64).reshape(3, 3)
  tr = float(np.clip(0.5 * (np.trace(R) - 1.0), -1.0, 1.0))
  theta = math.acos(tr)
  if theta < 1e-9:
    return 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
  if math.pi - theta < 1e-5:
    # Near pi: extract axis from symmetric part (R + I)/2
    B = 0.5 * (R + np.eye(3, dtype=np.float64))
    idx = int(np.argmax(np.diag(B)))
    axis = B[:, idx]
    axis = axis / max(float(np.linalg.norm(axis)), 1e-12)
    return theta * axis
  return (0.5 * theta / math.sin(theta)) * np.array(
      [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
      dtype=np.float64,
  )


def project_so3(R: np.ndarray) -> np.ndarray:
  U, _, Vt = np.linalg.svd(np.asarray(R, dtype=np.float64).reshape(3, 3))
  R_clean = U @ Vt
  if np.linalg.det(R_clean) < 0.0:
    U[:, -1] *= -1.0
    R_clean = U @ Vt
  return R_clean


def quat_wxyz_to_rot(q: np.ndarray | list[float] | tuple[float, ...]) -> np.ndarray:
  w, x, y, z = [float(v) for v in q]
  n = math.sqrt(w * w + x * x + y * y + z * z)
  if n < 1e-12:
    return np.eye(3, dtype=np.float64)
  w, x, y, z = w / n, x / n, y / n, z / n
  return np.array(
      [
          [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
          [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
          [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
      ],
      dtype=np.float64,
  )


def rot_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
  R = project_so3(R)
  tr = R[0, 0] + R[1, 1] + R[2, 2]
  if tr > 0.0:
    s = 2.0 * math.sqrt(tr + 1.0)
    q = np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
  elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
    s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
    q = np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
  elif R[1, 1] > R[2, 2]:
    s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
    q = np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s])
  else:
    s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
    q = np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s])
  q = q / np.linalg.norm(q)
  if q[0] < 0.0:
    q = -q
  return q


def rot_to_euler_zyx_deg(R: np.ndarray) -> tuple[float, float, float]:
  """Intrinsic ZYX (roll_x, pitch_y, yaw_z) in degrees."""
  R = project_so3(R)
  sy = -float(np.clip(R[2, 0], -1.0, 1.0))
  pitch = math.asin(sy)
  if abs(abs(sy) - 1.0) < 1e-6:
    roll = 0.0
    yaw = math.atan2(-R[0, 1], R[1, 1])
  else:
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
  return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def make_se3(R: np.ndarray, t: np.ndarray | list[float]) -> np.ndarray:
  T = np.eye(4, dtype=np.float64)
  T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
  T[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
  return T


def se3_from_pos_quat(pos: np.ndarray | list[float], quat_wxyz: np.ndarray | list[float]) -> np.ndarray:
  return make_se3(quat_wxyz_to_rot(quat_wxyz), pos)


def se3_to_pos_quat(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  return T[:3, 3].copy(), rot_to_quat_wxyz(T[:3, :3])


def se3_inv(T: np.ndarray) -> np.ndarray:
  R = T[:3, :3]
  t = T[:3, 3]
  out = np.eye(4, dtype=np.float64)
  out[:3, :3] = R.T
  out[:3, 3] = -(R.T @ t)
  return out


def se3_from_vec6(x: np.ndarray) -> np.ndarray:
  """6-vector [tx, ty, tz, rx, ry, rz] -> 4x4 SE(3) matrix."""
  x = np.asarray(x, dtype=np.float64).reshape(6)
  return make_se3(so3_exp(x[3:6]), x[0:3])


def se3_to_vec6(T: np.ndarray) -> np.ndarray:
  return np.concatenate([T[:3, 3], so3_log(T[:3, :3])])


def pose_error_mm_deg(T_a: np.ndarray, T_b: np.ndarray) -> tuple[float, float]:
  """Returns (translation_error_mm, rotation_error_deg) between two 4x4 SE(3) poses."""
  d_t = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3])) * 1000.0
  d_R = T_a[:3, :3].T @ T_b[:3, :3]
  d_deg = math.degrees(float(np.linalg.norm(so3_log(d_R))))
  return d_t, d_deg


def average_se3(transforms: list[np.ndarray]) -> np.ndarray:
  """Computes Karcher/chordal mean of a list of 4x4 SE(3) transforms."""
  assert len(transforms) > 0
  t_mean = np.mean([T[:3, 3] for T in transforms], axis=0)
  R_mean = project_so3(np.sum([T[:3, :3] for T in transforms], axis=0))
  # 3 iterations of tangent-space Karcher refinement
  for _ in range(3):
    delta = np.mean([so3_log(R_mean.T @ T[:3, :3]) for T in transforms], axis=0)
    R_mean = project_so3(R_mean @ so3_exp(delta))
  return make_se3(R_mean, t_mean)


def cv_cam_to_mj_cam(T_parent_cam_cv: np.ndarray) -> np.ndarray:
  """Converts a camera pose from OpenCV optical frame to MuJoCo <camera> frame."""
  return make_se3(T_parent_cam_cv[:3, :3] @ R_CV_TO_MJ, T_parent_cam_cv[:3, 3])


def mj_cam_to_cv_cam(T_parent_cam_mj: np.ndarray) -> np.ndarray:
  """Converts a MuJoCo <camera> pose back to OpenCV optical frame."""
  return make_se3(T_parent_cam_mj[:3, :3] @ R_CV_TO_MJ, T_parent_cam_mj[:3, 3])


def fovy_from_fy(fy: float, image_height: int) -> float:
  """Vertical field of view in degrees for MuJoCo <camera fovy=...>."""
  return math.degrees(2.0 * math.atan2(0.5 * float(image_height), float(fy)))


# ---------------------------------------------------------------------------
# Exact YAM Forward Kinematics Parsed Directly From dragonbot.xml
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class _JointLink:
  name: str
  pos: np.ndarray
  quat_wxyz: np.ndarray
  joint_name: str
  joint_axis: np.ndarray
  joint_pos: np.ndarray


class YamKinematics:
  """Exact 6-DOF YAM forward kinematics parsed directly from `dragonbot.xml`.

  Computes `T_yam_ee(q)` (`yam_mount -> link_6`) and `T_base_ee(q)` (`base_link -> link_6`)
  matching MuJoCo `MjData.xpos`/`xmat` to ~1e-12 m without requiring `mujoco` at runtime.
  """

  def __init__(self, xml_path: Path = DRAGONBOT_XML) -> None:
    self.xml_path = Path(xml_path)
    tree = ET.parse(self.xml_path)
    root = tree.getroot()
    worldbody = root.find("worldbody")
    if worldbody is None:
      raise ValueError(f"No <worldbody> found in {self.xml_path}")

    base_body = self._find_body(worldbody, "base_link")
    yam_body = self._find_body(base_body, "yam_mount")
    self.T_base_yam_xml = self._parse_body_pose(yam_body)

    links: list[_JointLink] = []
    cur = yam_body
    for idx in range(1, 7):
      bname = f"link_{idx}"
      child = None
      for sub in cur.findall("body"):
        if sub.attrib.get("name") == bname:
          child = sub
          break
      if child is None:
        raise ValueError(f"Expected body '{bname}' inside '{cur.attrib.get('name')}'")
      j_elem = child.find("joint")
      if j_elem is None:
        raise ValueError(f"Body '{bname}' missing <joint>")
      pos = np.fromstring(child.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64)
      quat = np.fromstring(child.attrib.get("quat", "1 0 0 0"), sep=" ", dtype=np.float64)
      jpos = np.fromstring(j_elem.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64)
      jaxis = np.fromstring(j_elem.attrib.get("axis", "0 0 1"), sep=" ", dtype=np.float64)
      jaxis = jaxis / np.linalg.norm(jaxis)
      links.append(
          _JointLink(
              name=bname,
              pos=pos,
              quat_wxyz=quat,
              joint_name=j_elem.attrib.get("name", f"joint{idx}"),
              joint_axis=jaxis,
              joint_pos=jpos,
          )
      )
      cur = child
    self._links = tuple(links)

  @staticmethod
  def _find_body(parent: ET.Element, name: str) -> ET.Element:
    for elem in parent.iter("body"):
      if elem.attrib.get("name") == name:
        return elem
    raise ValueError(f"Body '{name}' not found")

  @staticmethod
  def _parse_body_pose(body: ET.Element) -> np.ndarray:
    pos = np.fromstring(body.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64)
    quat = np.fromstring(body.attrib.get("quat", "1 0 0 0"), sep=" ", dtype=np.float64)
    return se3_from_pos_quat(pos, quat)

  def fk_yam_ee(self, q: np.ndarray | list[float]) -> np.ndarray:
    """Returns 4x4 SE(3) `T_yam_link6` for 6-DOF joint angles `q` (radians)."""
    q = np.asarray(q, dtype=np.float64).reshape(6)
    T = np.eye(4, dtype=np.float64)
    for link, qi in zip(self._links, q):
      T_fixed = se3_from_pos_quat(link.pos, link.quat_wxyz)
      # Joint rotation around link.joint_axis passing through link.joint_pos
      R_j = so3_exp(link.joint_axis * float(qi))
      p_j = link.joint_pos - R_j @ link.joint_pos
      T = T @ T_fixed @ make_se3(R_j, p_j)
    return T

  def fk_base_ee(
      self,
      q: np.ndarray | list[float],
      T_base_yam: np.ndarray | None = None,
  ) -> np.ndarray:
    """Returns 4x4 SE(3) `T_base_link6`."""
    T_by = self.T_base_yam_xml if T_base_yam is None else T_base_yam
    return T_by @ self.fk_yam_ee(q)


def load_t_base_yam(
    path: Path = T_BASE_YAM_PATH,
    xml_path: Path = DRAGONBOT_XML,
) -> tuple[np.ndarray, str]:
  """Loads calibrated `T_base_yam` from JSON if present, else from `dragonbot.xml`."""
  if path.exists():
    raw = json.loads(path.read_text(encoding="utf-8"))
    if "T_base_yam" in raw:
      return np.asarray(raw["T_base_yam"], dtype=np.float64).reshape(4, 4), str(path)
    if "pos" in raw and "quat_wxyz" in raw:
      return se3_from_pos_quat(raw["pos"], raw["quat_wxyz"]), str(path)
  kin = YamKinematics(xml_path)
  return kin.T_base_yam_xml.copy(), f"{xml_path} (uncalibrated prior)"


# ---------------------------------------------------------------------------
# Nonlinear Least Squares (SciPy soft_l1 with pure-NumPy Huber-LM fallback)
# ---------------------------------------------------------------------------


def robust_least_squares(
    residual_fn: Callable[[np.ndarray], np.ndarray],
    x0: np.ndarray,
    f_scale: float = 1.0,
    max_nfev: int = 200,
) -> tuple[np.ndarray, np.ndarray]:
  """Minimizes robust Huber/soft_l1 loss on `residual_fn(x)`."""
  x0 = np.asarray(x0, dtype=np.float64).copy()
  try:
    from scipy.optimize import least_squares  # type: ignore

    res = least_squares(
        residual_fn,
        x0,
        method="trf",
        loss="soft_l1",
        f_scale=f_scale,
        max_nfev=max_nfev,
    )
    return res.x, res.fun
  except ImportError:
    pass

  # Pure-NumPy Huber-weighted Levenberg-Marquardt with central finite differences
  x = x0.copy()
  r = residual_fn(x)
  lam = 1e-3
  eps = 1e-6

  def huber_weights(res_vec: np.ndarray) -> np.ndarray:
    a = np.abs(res_vec)
    return np.where(a <= f_scale, 1.0, f_scale / np.maximum(a, 1e-12))

  def cost_of(res_vec: np.ndarray) -> float:
    a = np.abs(res_vec)
    quad = 0.5 * res_vec * res_vec
    lin = f_scale * (a - 0.5 * f_scale)
    return float(np.sum(np.where(a <= f_scale, quad, lin)))

  cur_cost = cost_of(r)
  n = len(x)
  for _ in range(max_nfev):
    J = np.empty((len(r), n), dtype=np.float64)
    for j in range(n):
      step = eps * max(1.0, abs(x[j]))
      xp = x.copy()
      xm = x.copy()
      xp[j] += step
      xm[j] -= step
      J[:, j] = (residual_fn(xp) - residual_fn(xm)) / (2.0 * step)

    w = huber_weights(r)
    Jw = J * w[:, None]
    H = J.T @ Jw
    g = J.T @ (w * r)
    diag = np.maximum(np.diag(H), 1e-6)
    try:
      dx = -np.linalg.solve(H + lam * np.diag(diag), g)
    except np.linalg.LinAlgError:
      lam *= 10.0
      continue

    if float(np.linalg.norm(dx)) < 1e-10:
      break

    x_new = x + dx
    r_new = residual_fn(x_new)
    new_cost = cost_of(r_new)
    if new_cost < cur_cost:
      x, r, cur_cost = x_new, r_new, new_cost
      lam = max(lam * 0.3, 1e-9)
      if abs(cur_cost - new_cost) < 1e-12 and float(np.linalg.norm(dx)) < 1e-8:
        break
    else:
      lam = min(lam * 5.0, 1e9)
  return x, r


# ---------------------------------------------------------------------------
# Safe dragonbot.xml Updaters (Preserve Comments & Formatting)
# ---------------------------------------------------------------------------


def _backup_once(path: Path) -> Path:
  bak = path.with_suffix(path.suffix + ".bak")
  if not bak.exists():
    shutil.copy2(path, bak)
  return bak


def update_yam_mount_in_xml(
    T_base_yam: np.ndarray,
    xml_path: Path = DRAGONBOT_XML,
) -> tuple[str, str]:
  """Updates `<body name="yam_mount" pos="..." quat="...">` in `dragonbot.xml`."""
  text = xml_path.read_text(encoding="utf-8")
  pos, quat = se3_to_pos_quat(T_base_yam)
  pos_str = f"{pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f}"
  quat_str = f"{quat[0]:.6f} {quat[1]:.6f} {quat[2]:.6f} {quat[3]:.6f}"

  pattern = re.compile(r'(<body\s+name="yam_mount"[^>]*?>)')
  m = pattern.search(text)
  if not m:
    raise ValueError(f'Could not find <body name="yam_mount" ...> in {xml_path}')
  old_tag = m.group(1)
  new_tag = re.sub(r'pos="[^"]*"', f'pos="{pos_str}"', old_tag)
  if 'quat="' in new_tag:
    new_tag = re.sub(r'quat="[^"]*"', f'quat="{quat_str}"', new_tag)
  else:
    new_tag = new_tag.replace('pos="', f'quat="{quat_str}" pos="', 1)

  _backup_once(xml_path)
  xml_path.write_text(text[:m.start(1)] + new_tag + text[m.end(1):], encoding="utf-8")
  return old_tag, new_tag


def _find_camera_holder_transform(
    xml_path: Path,
    cam_name: str,
    parent_body: str | None = None,
) -> tuple[np.ndarray, ET.Element | None, str]:
  """Finds `<camera name=cam_name>` in XML and returns `(T_parent_holder, cam_elem, resolved_parent)`.

  Walks nested `<body>` elements starting from `parent_body` (or `base_link` / direct parent if None)
  using zero-joint body `pos`/`quat` so cameras mounted on kinematic sub-chains (e.g., DragonBot V0.3
  `base_link -> head_pan_link -> head_tilt_link -> head_cam`) compose cleanly into `parent_body`.
  """
  root = ET.parse(xml_path).getroot()
  worldbody = root.find("worldbody")
  if worldbody is None:
    return np.eye(4, dtype=np.float64), None, parent_body or "base_link"

  def _body_tf(body: ET.Element) -> np.ndarray:
    pos = np.fromstring(body.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64)
    quat = np.fromstring(body.attrib.get("quat", "1 0 0 0"), sep=" ", dtype=np.float64)
    return se3_from_pos_quat(pos, quat)

  def _search_under(body: ET.Element, T_acc: np.ndarray) -> tuple[np.ndarray, ET.Element] | None:
    for cam in body.findall("camera"):
      if cam.attrib.get("name") == cam_name:
        return T_acc, cam
    for child in body.findall("body"):
      res = _search_under(child, T_acc @ _body_tf(child))
      if res is not None:
        return res
    return None

  if parent_body is not None:
    for body in worldbody.iter("body"):
      if body.attrib.get("name") == parent_body:
        res = _search_under(body, np.eye(4, dtype=np.float64))
        if res is not None:
          return res[0], res[1], parent_body
        return np.eye(4, dtype=np.float64), None, parent_body

  # Default parent inference: link_6 for wrist_cam, else base_link
  default_parent = "link_6" if cam_name == "wrist_cam" else "base_link"
  for body in worldbody.iter("body"):
    if body.attrib.get("name") == default_parent:
      res = _search_under(body, np.eye(4, dtype=np.float64))
      if res is not None:
        return res[0], res[1], default_parent
  return np.eye(4, dtype=np.float64), None, default_parent


def get_camera_pose_in_parent_xml(
    xml_path: Path,
    cam_name: str,
    parent_body: str | None = None,
) -> tuple[np.ndarray, float, str] | None:
  """Returns `(T_parent_cam_mj, fovy_deg, parent_body)` composing nested bodies at zero joint angles."""
  T_parent_holder, cam_elem, resolved_parent = _find_camera_holder_transform(
      xml_path, cam_name, parent_body=parent_body
  )
  if cam_elem is None:
    return None
  pos = np.fromstring(cam_elem.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64)
  quat = np.fromstring(cam_elem.attrib.get("quat", "1 0 0 0"), sep=" ", dtype=np.float64)
  fovy = float(cam_elem.attrib.get("fovy", "0"))
  return T_parent_holder @ se3_from_pos_quat(pos, quat), fovy, resolved_parent


def update_camera_in_xml(
    cam_name: str,
    parent_body: str,
    T_parent_cam_cv: np.ndarray,
    fovy_deg: float,
    resolution: tuple[int, int],
    xml_path: Path = DRAGONBOT_XML,
) -> tuple[str, str]:
  """Updates or inserts a `<camera name="...">` in `dragonbot*.xml` from OpenCV extrinsics.

  Automatically handles cameras nested inside kinematic sub-bodies under `parent_body`
  (e.g. `base_link -> head_pan_link -> head_tilt_link -> head_cam` in `dragonbot_v03.xml`)
  by expressing the camera tag in its immediate enclosing body frame at zero joint angles.
  """
  text = xml_path.read_text(encoding="utf-8")
  T_mj_in_parent = cv_cam_to_mj_cam(T_parent_cam_cv)
  T_parent_holder, cam_elem, _ = _find_camera_holder_transform(
      xml_path, cam_name, parent_body=parent_body
  )
  T_mj_local = (
      se3_inv(T_parent_holder) @ T_mj_in_parent
      if cam_elem is not None
      else T_mj_in_parent
  )
  pos, quat = se3_to_pos_quat(T_mj_local)
  w, h = int(resolution[0]), int(resolution[1])

  new_tag = (
      f'<camera name="{cam_name}" '
      f'pos="{pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f}" '
      f'quat="{quat[0]:.6f} {quat[1]:.6f} {quat[2]:.6f} {quat[3]:.6f}" '
      f'fovy="{fovy_deg:.4f}" resolution="{w} {h}"/>'
  )

  # Replace existing `<camera name="cam_name" .../>` (possibly spanning multiple lines)
  cam_re = re.compile(rf'<camera\s+name="{re.escape(cam_name)}"[^>]*?/>', re.DOTALL)
  m = cam_re.search(text)
  _backup_once(xml_path)
  if m:
    old_tag = m.group(0)
    xml_path.write_text(text[:m.start()] + new_tag + text[m.end():], encoding="utf-8")
    return old_tag, new_tag

  # Otherwise insert right after `<body name="parent_body"...>` (or after `base_cam` for base_link)
  anchor_re = re.compile(rf'(<body\s+name="{re.escape(parent_body)}"[^>]*?>)')
  am = anchor_re.search(text)
  if not am:
    raise ValueError(f'Parent body "{parent_body}" not found in {xml_path}')
  # Determine indentation of parent body line
  line_start = text.rfind("\n", 0, am.start()) + 1
  indent = " " * (am.start() - line_start + 2)
  insert = f"\n{indent}<!-- Calibrated camera ({cam_name}) -->\n{indent}{new_tag}"
  xml_path.write_text(text[:am.end()] + insert + text[am.end():], encoding="utf-8")
  return "(inserted)", new_tag


# ---------------------------------------------------------------------------
# Lightweight YAML/JSON Persistence (No PyYAML Required)
# ---------------------------------------------------------------------------


def _format_yaml_value(val: Any, indent: int = 0) -> str:
  sp = " " * indent
  if val is None:
    return "null"
  if isinstance(val, bool):
    return "true" if val else "false"
  if isinstance(val, (int, float)):
    return repr(float(val)) if isinstance(val, float) else str(val)
  if isinstance(val, str):
    if val == "" or any(c in val for c in ":#{}[]&*!|>'\"%@`\n"):
      return json.dumps(val)
    return val
  if isinstance(val, (list, tuple)):
    if not val:
      return "[]"
    # Keep flat numeric / short lists inline for readability
    if all(isinstance(x, (int, float, bool, str)) for x in val) and len(val) <= 16:
      return "[" + ", ".join(_format_yaml_value(x) for x in val) + "]"
    lines = []
    for item in val:
      if isinstance(item, dict):
        sub = _format_yaml_value(item, indent + 2)
        lines.append(f"\n{sp}- " + sub.lstrip())
      else:
        lines.append(f"\n{sp}- " + _format_yaml_value(item, indent + 2))
    return "".join(lines)
  if isinstance(val, dict):
    if not val:
      return "{}"
    lines = []
    for k, v in val.items():
      if isinstance(v, dict) and v:
        lines.append(f"{sp}{k}:\n" + _format_yaml_value(v, indent + 2))
      elif isinstance(v, list) and v and not all(isinstance(x, (int, float, bool, str)) for x in v):
        lines.append(f"{sp}{k}:" + _format_yaml_value(v, indent + 2))
      else:
        lines.append(f"{sp}{k}: {_format_yaml_value(v, indent + 2)}")
    return "\n".join(lines)
  return json.dumps(val)


def save_yaml_config(path: Path, data: dict[str, Any]) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  header = (
      "# DragonBot V0.2 Camera Calibration (OpenCV optical + MuJoCo frames)\n"
      "# Generated by scripts/calibration/calibrate_hand_eye.py\n"
  )
  try:
    import yaml  # type: ignore

    body = yaml.safe_dump(data, sort_keys=False, default_flow_style=None)
  except ImportError:
    body = _format_yaml_value(data, indent=0) + "\n"
  path.write_text(header + body, encoding="utf-8")


def load_yaml_config(path: Path) -> dict[str, Any]:
  if not path.exists():
    return {}
  raw = path.read_text(encoding="utf-8")
  try:
    import yaml  # type: ignore

    return yaml.safe_load(raw) or {}
  except ImportError:
    pass

  # Companion JSON fallback if PyYAML is absent
  json_sidecar = path.with_suffix(".json")
  if json_sidecar.exists():
    return json.loads(json_sidecar.read_text(encoding="utf-8"))

  # Minimal indentation-based parser for our generated YAML structure
  return _parse_simple_yaml(raw)


def _parse_scalar(s: str) -> Any:
  s = s.strip()
  if s in ("null", "~", ""):
    return None
  if s == "true":
    return True
  if s == "false":
    return False
  if s.startswith("[") and s.endswith("]"):
    return json.loads(s)
  if s.startswith("{") and s.endswith("}"):
    return json.loads(s)
  if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
    return s[1:-1]
  try:
    return int(s)
  except ValueError:
    pass
  try:
    return float(s)
  except ValueError:
    return s


def _parse_simple_yaml(text: str) -> dict[str, Any]:
  root: dict[str, Any] = {}
  stack: list[tuple[int, dict[str, Any]]] = [(-1, root)]
  for raw_line in text.splitlines():
    stripped = raw_line.strip()
    if not stripped or stripped.startswith("#"):
      continue
    indent = len(raw_line) - len(raw_line.lstrip(" "))
    while len(stack) > 1 and indent <= stack[-1][0]:
      stack.pop()
    parent = stack[-1][1]
    if ":" not in stripped:
      continue
    k, _, v = stripped.partition(":")
    k = k.strip()
    v = v.strip()
    if v == "":
      child: dict[str, Any] = {}
      parent[k] = child
      stack.append((indent, child))
    else:
      parent[k] = _parse_scalar(v)
  return root
