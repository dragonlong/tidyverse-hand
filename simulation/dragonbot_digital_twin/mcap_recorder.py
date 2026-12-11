"""Native MCAP recorder for DragonBot V0.3 real-world & sim teleoperation demos.

Writes standard Foxglove/ROS2-compatible ``.mcap`` episodes under ``logs/teleop_demos/``
with cleanly separated channels for:
  - ``/cmd/yam_joint_target``      (commanded 6-DOF arm targets & EE pose sent to YAM)
  - ``/cmd/hand_joint_control``    (sanitized 16-DOF /right/joint_control + 6 sliders)
  - ``/state/yam_joint_states``    (real YAM joint feedback & tracking delta)
  - ``/state/hand_actuator_states``(real Aero Hand actuations, currents mA, temps C)
  - ``/teleop/quest3_multimodal``  (Left Touch Plus controller + Right Hand + Head)
  - ``/safety/guard``              (collision guard, tiered floor margins, latch state)

Also exposes ``write_camera_frame(...)`` so compressed camera topics
(``/camera/wrist_cam``, ``/camera/base_cam``, ``/camera/head_cam``) plug into the exact
same ``.mcap`` container in Phase 2 without changing the file format.
"""

from __future__ import annotations

import json
from pathlib import Path
import time
from typing import Any

from mcap.writer import CompressionType, Writer

_REPO_ROOT = Path(__file__).resolve().parents[2]
TELEOP_DEMOS_DIR = _REPO_ROOT / "logs" / "teleop_demos"

_CHANNEL_SPECS: dict[str, str] = {
    "/cmd/yam_joint_target": "dragonbot.cmd.YamJointTarget",
    "/cmd/hand_joint_control": "dragonbot.cmd.HandJointControl",
    "/state/yam_joint_states": "dragonbot.state.YamJointStates",
    "/state/hand_actuator_states": "dragonbot.state.HandActuatorStates",
    "/teleop/quest3_multimodal": "dragonbot.teleop.Quest3Multimodal",
    "/safety/guard": "dragonbot.safety.GuardStatus",
}


class TeleopMcapRecorder:
  """Streams timestamped commanded actions and robot proprioception to an MCAP file."""

  def __init__(self, out_dir: Path | str = TELEOP_DEMOS_DIR) -> None:
    self.out_dir = Path(out_dir)
    self._fh: Any = None
    self._writer: Writer | None = None
    self._channel_ids: dict[str, int] = {}
    self._path: Path | None = None
    self._t0: float = 0.0
    self.frame_count: int = 0
    self.last_saved_path: Path | None = None

  @property
  def recording(self) -> bool:
    return self._writer is not None

  @property
  def active_path(self) -> str:
    if self._path is not None:
      return str(self._path)
    if self.last_saved_path is not None:
      return str(self.last_saved_path)
    return ""

  def start(self, tag: str = "dragonbot_v03", metadata: dict[str, str] | None = None) -> Path:
    self.stop()
    self.out_dir.mkdir(parents=True, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    path = self.out_dir / f"{tag}_{ts}.mcap"
    fh = path.open("wb")
    writer = Writer(fh, compression=CompressionType.ZSTD)
    writer.start(profile="dragonbot_v03_teleop", library="dragonbot_digital_twin")

    meta = {
        "robot_version": "v03",
        "schema_version": "dragonbot_teleop_mcap_v1",
        "created_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    if metadata:
      for k, v in metadata.items():
        meta[str(k)] = str(v)
    writer.add_metadata("session", meta)

    ch_ids: dict[str, int] = {}
    for topic, schema_name in _CHANNEL_SPECS.items():
      sid = writer.register_schema(
          name=schema_name,
          encoding="jsonschema",
          data=json.dumps({"title": schema_name, "type": "object"}).encode("utf-8"),
      )
      ch_ids[topic] = writer.register_channel(
          topic=topic,
          message_encoding="json",
          schema_id=sid,
      )

    self._fh = fh
    self._writer = writer
    self._channel_ids = ch_ids
    self._path = path
    self._t0 = time.monotonic()
    self.frame_count = 0
    return path

  def _write_json(self, topic: str, payload: dict[str, Any], ts_ns: int) -> None:
    if self._writer is None:
      return
    cid = self._channel_ids.get(topic)
    if cid is None:
      return
    raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    self._writer.add_message(
        channel_id=cid,
        log_time=ts_ns,
        publish_time=ts_ns,
        data=raw,
    )

  def record_step(
      self,
      *,
      armed: bool,
      send_arm_real: bool,
      send_hand_real: bool,
      cmd_arm_q: list[float],
      target_arm_q: list[float],
      cmd_hand_q16: list[float],
      hand_sliders: list[float],
      hand_preset: str,
      ee_pos_base: list[float],
      ee_rpy_deg: list[float],
      ee_quat_wxyz: list[float],
      real_arm_vel_cap: float,
      has_real_arm: bool,
      real_arm_q: list[float],
      max_arm_err_rad: float,
      bridge_latency_ms: float,
      has_real_hand: bool,
      real_hand_actuations: list[float] | None,
      real_hand_currents_ma: list[float] | None,
      real_hand_temps_c: list[float] | None,
      hand_latched: bool,
      head_pan_tilt_rad: list[float],
      collision_safe: bool,
      min_clearance_mm: float,
      rigid_floor_mm: float,
      finger_floor_mm: float,
      collision_msg: str,
      teleop_meta: dict[str, Any] | None = None,
  ) -> None:
    if self._writer is None:
      return
    ts_ns = time.time_ns()
    t_rel = round(time.monotonic() - self._t0, 4)

    self._write_json(
        "/cmd/yam_joint_target",
        {
            "t_rel_s": t_rel,
            "armed": bool(armed),
            "send_arm_real": bool(send_arm_real),
            "q_cmd": [round(float(v), 5) for v in cmd_arm_q[:6]],
            "q_target": [round(float(v), 5) for v in target_arm_q[:6]],
            "ee_pos_base": [round(float(v), 5) for v in ee_pos_base[:3]],
            "ee_rpy_deg": [round(float(v), 2) for v in ee_rpy_deg[:3]],
            "ee_quat_wxyz": [round(float(v), 5) for v in ee_quat_wxyz[:4]],
            "head_pan_tilt_rad": [round(float(v), 4) for v in head_pan_tilt_rad[:2]],
            "vel_cap_rad_s": round(float(real_arm_vel_cap), 3),
        },
        ts_ns,
    )

    self._write_json(
        "/cmd/hand_joint_control",
        {
            "t_rel_s": t_rel,
            "armed": bool(armed),
            "send_hand_real": bool(send_hand_real),
            "q16_rad": [round(float(v), 5) for v in cmd_hand_q16[:16]],
            "sliders_6": [round(float(v), 4) for v in hand_sliders[:6]],
            "preset": str(hand_preset),
        },
        ts_ns,
    )

    self._write_json(
        "/state/yam_joint_states",
        {
            "t_rel_s": t_rel,
            "has_real_arm": bool(has_real_arm),
            "q_actual": [round(float(v), 5) for v in real_arm_q[:6]],
            "tracking_err_rad": round(float(max_arm_err_rad), 5),
            "bridge_latency_ms": round(float(bridge_latency_ms), 2),
        },
        ts_ns,
    )

    self._write_json(
        "/state/hand_actuator_states",
        {
            "t_rel_s": t_rel,
            "has_real_hand": bool(has_real_hand),
            "actuations_deg": [round(float(v), 2) for v in (real_hand_actuations or [])],
            "currents_ma": [round(float(v), 1) for v in (real_hand_currents_ma or [])],
            "temps_c": [round(float(v), 1) for v in (real_hand_temps_c or [])],
            "hand_latched": bool(hand_latched),
        },
        ts_ns,
    )

    if teleop_meta is not None:
      tm = dict(teleop_meta)
      tm["t_rel_s"] = t_rel
      self._write_json("/teleop/quest3_multimodal", tm, ts_ns)

    self._write_json(
        "/safety/guard",
        {
            "t_rel_s": t_rel,
            "collision_safe": bool(collision_safe),
            "min_clearance_mm": round(float(min_clearance_mm), 2),
            "rigid_floor_mm": round(float(rigid_floor_mm), 2),
            "finger_floor_mm": round(float(finger_floor_mm), 2),
            "violation": str(collision_msg),
        },
        ts_ns,
    )

    self.frame_count += 1

  def write_camera_frame(
      self,
      cam_name: str,
      jpeg_bytes: bytes,
      width: int,
      height: int,
      ts_ns: int | None = None,
  ) -> None:
    """Extensible hook for Phase-2 synchronized camera streams inside the same MCAP."""
    if self._writer is None:
      return
    topic = f"/camera/{cam_name}/jpeg"
    cid = self._channel_ids.get(topic)
    if cid is None:
      sid = self._writer.register_schema(
          name="dragonbot.camera.CompressedImage",
          encoding="raw",
          data=b"",
      )
      cid = self._writer.register_channel(
          topic=topic,
          message_encoding="image/jpeg",
          schema_id=sid,
          metadata={"width": str(int(width)), "height": str(int(height))},
      )
      self._channel_ids[topic] = cid
    t = int(ts_ns) if ts_ns is not None else time.time_ns()
    self._writer.add_message(channel_id=cid, log_time=t, publish_time=t, data=jpeg_bytes)

  def stop(self) -> Path | None:
    if self._writer is None:
      return None
    try:
      self._writer.finish()
    finally:
      self._writer = None
      if self._fh is not None:
        try:
          self._fh.flush()
          self._fh.close()
        except OSError:
          pass
      self._fh = None
      self._channel_ids.clear()
      self.last_saved_path = self._path
      self._path = None
    return self.last_saved_path
