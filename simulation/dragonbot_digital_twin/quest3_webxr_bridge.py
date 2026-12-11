"""Meta Quest 3 WebXR Multimodal Bridge (Left Touch Plus Controller + Right Bare Hand + Haptics).

Runs a single-port HTTP + WebSocket server (default ``127.0.0.1:8766``) that works
over USB via ``adb reverse tcp:8766 tcp:8766`` so Meta Quest Browser opens
``http://localhost:8766/`` in a Secure Context with ZERO SSL certificate prompts
and ZERO Unity builds.

Streams at 60-72 Hz:
  - **Left Quest 3 Touch Plus Controller**: 6-DOF grip pose (filtered by adaptive
    1-Euro + occlusion guard), Grip squeeze, Index Trigger, X, Y, Thumbstick click
    & X/Y axes, PLUS **real hardware vibration haptics** pushed from MacBook!
  - **Right Bare Hand** (WebXR ``hand-tracking``): 21 canonical joints retargeted
    directly to calibrated DragonBot V0.3 Aero Hand sliders.
  - **Head Pose**: 6-DOF viewer pose for automatic neck-mount chest yaw alignment.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
import http
import json
import math
import queue
import threading
import time
from typing import Any

import numpy as np
from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response

from quest3_hand import (
    FILTER_PRESETS,
    Quest3PoseFilter,
    SO3OneEuroFilter,
    THUMB_ABD_SLIDER_MAX,
    THUMB_ABD_SLIDER_MIN,
    VectorOneEuroFilter,
    _quat_wxyz_to_rot_mat,
    _rot_mat_to_quat_wxyz,
    clamp_hand_sliders,
)


# Exact orthogonal rotation matrix mapping WebXR right-handed Y-up (+X Right, +Y Up, -Z Fwd)
# to DragonBot FLU right-handed Z-up (+X Fwd, +Y Left, +Z Up): det(B) = +1.
_B_XR_TO_FLU = np.array(
    [
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=np.float64,
)

# 21-joint finger chains matching hand_tracking_sdk.JointName order
_CHAINS_21: dict[str, tuple[int, ...]] = {
    "thumb":  (0, 1, 2, 3, 4),
    "index":  (0, 5, 6, 7, 8),
    "middle": (0, 9, 10, 11, 12),
    "ring":   (0, 13, 14, 15, 16),
    "little": (0, 17, 18, 19, 20),
}


def xr_pos_to_flu(pos_xyz: list[float] | np.ndarray) -> np.ndarray:
  x, y, z = float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])
  return np.array([-z, -x, y], dtype=np.float64)


def xr_quat_xyzw_to_flu_rot(quat_xyzw: list[float] | np.ndarray) -> np.ndarray:
  qx, qy, qz, qw = float(quat_xyzw[0]), float(quat_xyzw[1]), float(quat_xyzw[2]), float(quat_xyzw[3])
  r_xr = _quat_wxyz_to_rot_mat(np.array([qw, qx, qy, qz], dtype=np.float64))
  return _B_XR_TO_FLU @ r_xr @ _B_XR_TO_FLU.T


def retarget_points21_to_aero_sliders(pts_local_flu: np.ndarray) -> tuple[list[float], dict[str, float], float]:
  """Pure-NumPy retargeter from 21 wrist-local FLU landmarks to calibrated V0.3 Aero Hand sliders."""
  pts = np.asarray(pts_local_flu, dtype=np.float64)
  curl_sums: dict[str, float] = {}
  for name, chain in _CHAINS_21.items():
    ang_sum = 0.0
    for i in range(1, len(chain) - 1):
      v1 = pts[chain[i]] - pts[chain[i - 1]]
      v2 = pts[chain[i + 1]] - pts[chain[i]]
      n1 = float(np.linalg.norm(v1))
      n2 = float(np.linalg.norm(v2))
      if n1 > 1e-6 and n2 > 1e-6:
        cos_a = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
        ang_sum += math.acos(cos_a)
    curl_sums[name] = ang_sum

  def _c01(v: float) -> float:
    return float(max(0.0, min(1.0, v)))

  idx_s = _c01((curl_sums["index"] - 0.22) / (3.25 - 0.22))
  mid_s = _c01((curl_sums["middle"] - 0.22) / (3.25 - 0.22))
  rng_s = _c01((curl_sums["ring"] - 0.22) / (3.25 - 0.22))
  pnk_s = _c01((curl_sums["little"] - 0.22) / (3.05 - 0.22))
  th_flex = _c01((curl_sums["thumb"] - 0.20) / (1.60 - 0.20))

  wrist = pts[0]
  th_mcp = pts[2]
  th_tip = pts[4]
  idx_mcp = pts[5]
  mid_mcp = pts[9]
  pnk_mcp = pts[17]

  v_idx = idx_mcp - wrist
  v_mid = mid_mcp - wrist
  v_pnk = pnk_mcp - wrist
  v_th = th_tip - th_mcp

  palm_n = np.cross(v_idx, v_pnk)
  nn = float(np.linalg.norm(palm_n))
  palm_n = (palm_n / nn) if nn > 1e-6 else np.array([0.0, 0.0, 1.0])
  palm_fwd = v_mid / max(float(np.linalg.norm(v_mid)), 1e-6)
  v_th_n = v_th / max(float(np.linalg.norm(v_th)), 1e-6)

  pinch_dist = float(np.linalg.norm(th_tip - pts[8]))
  pinch_opp = _c01((0.095 - pinch_dist) / 0.065)
  geom_opp = _c01(abs(float(np.dot(v_th_n, palm_n))) * 1.15 + max(0.0, float(np.dot(v_th_n, palm_fwd)) - 0.35) * 0.65)
  th_abd = float(THUMB_ABD_SLIDER_MIN + max(pinch_opp, geom_opp) * (THUMB_ABD_SLIDER_MAX - THUMB_ABD_SLIDER_MIN))

  sliders = clamp_hand_sliders([th_abd, th_flex, idx_s, mid_s, rng_s, pnk_s]).tolist()
  return sliders, curl_sums, pinch_dist


@dataclass
class LeftControllerState:
  """Live state of the physical Meta Quest 3 Left Touch Plus Controller."""

  connected: bool = False
  active: bool = False
  rx_hz: float = 0.0
  frame_count: int = 0
  glitches_rejected: int = 0
  track_state: str = "WAITING"
  last_frame_mono: float = 0.0

  pos_flu: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
  rot_flu: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))

  # Physical Quest 3 Left Touch Plus Controller inputs
  grip_val: float = 0.0
  grip_pressed: bool = False
  trigger_val: float = 0.0
  trigger_pressed: bool = False
  btn_x: bool = False
  btn_y: bool = False
  btn_stick: bool = False
  stick_x: float = 0.0
  stick_y: float = 0.0


@dataclass
class WebXRHandState:
  """Live state of Right Bare Hand streamed over WebXR."""

  active: bool = False
  rx_hz: float = 0.0
  frame_count: int = 0
  glitches_rejected: int = 0
  confidence: float = 0.0
  track_state: str = "WAITING"
  last_frame_mono: float = 0.0

  wrist_pos_flu: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
  wrist_rot_flu: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
  landmarks_wrist_local: np.ndarray = field(default_factory=lambda: np.zeros((21, 3), dtype=np.float64))
  retargeted_sliders: list[float] = field(
      default_factory=lambda: [THUMB_ABD_SLIDER_MIN, 0.0, 0.0, 0.0, 0.0, 0.0]
  )
  finger_curls_rad: dict[str, float] = field(default_factory=dict)
  pinch_dist_m: float = 0.10


@dataclass
class WebXRTelemetry:
  """Combined multimodal WebXR telemetry snapshot."""

  server_running: bool = False
  client_connected: bool = False
  port: int = 8766
  last_error: str = ""
  left_ctrl: LeftControllerState = field(default_factory=LeftControllerState)
  right_hand: WebXRHandState = field(default_factory=WebXRHandState)
  has_head_pose: bool = False
  head_pos_flu: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
  head_rot_flu: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))


# Self-contained Quest 3 Browser WebXR Multimodal page (served at http://localhost:8766/)
WEBXR_CLIENT_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>DragonBot V0.3 Quest 3 Multimodal Teleop</title>
<style>
  body { background:#0e131b; color:#e8eef7; font-family:-apple-system,system-ui,sans-serif;
         margin:0; padding:24px; display:flex; flex-direction:column; align-items:center; gap:16px; }
  h1 { margin:0; font-size:26px; color:#5eead4; }
  .card { background:#182130; border:1px solid #2b3b55; border-radius:14px; padding:18px 22px;
          width:min(680px, 94vw); box-sizing:border-box; }
  .row { display:flex; gap:12px; flex-wrap:wrap; align-items:center; }
  button { font-size:20px; font-weight:700; padding:16px 26px; border-radius:12px; border:none;
           cursor:pointer; color:#fff; }
  #btnStart { background:#10b981; flex:1; min-width:260px; }
  #btnStart.active { background:#ef4444; }
  #btnVib { background:#3b82f6; }
  .badge { padding:6px 12px; border-radius:8px; font-weight:700; font-size:15px; background:#253247; }
  .ok { background:#065f46; color:#6ee7b7; }
  .warn { background:#78350f; color:#fde68a; }
  pre { background:#0b0f16; padding:12px; border-radius:10px; font-size:14px; overflow:auto; margin:8px 0 0; }
  ul { margin:8px 0 0 18px; line-height:1.6; }
</style>
</head>
<body>
  <h1>DragonBot V0.3 — Quest 3 Multimodal Teleop (v2)</h1>
  <div class="card">
    <div class="row">
      <button id="btnStart">START MULTIMODAL TELEOP (AR)</button>
      <button id="btnVib">Test Left Vibration</button>
    </div>
    <div class="row" style="margin-top:14px">
      <span id="wsBadge" class="badge warn">WS: connecting...</span>
      <span id="xrBadge" class="badge">XR: idle</span>
      <span id="lcBadge" class="badge">Left Controller: --</span>
      <span id="rhBadge" class="badge">Right Hand: --</span>
    </div>
    <pre id="statusLog">Ready (v2 Multimodal). Hold Left Quest Controller in left hand; keep right hand bare.
Tap START above, then hang Quest 3 around your neck!</pre>
  </div>
  <div class="card">
    <strong>Left Quest 3 Controller Button Map:</strong>
    <ul>
      <li><b>GRIP (Side Squeeze — HOLD)</b>: Move YAM Arm 6-DOF EE relatively (360&deg; SO(3), release = stop &amp; rest)</li>
      <li><b>TRIGGER (Index — HOLD)</b>: Fine 0.40x precision mode while moving near shoe/shelf</li>
      <li><b>X Button (Lower — TAP)</b>: ENTER / EXIT Right Hand Tele-Op (STANDBY &harr; LIVE)</li>
      <li><b>Y Button (Upper — TAP)</b>: Reset Arm to natural Ready hover pose (ready to go down)</li>
      <li><b>Joystick Press (Round Stick)</b>: Start / Stop Ego Demo Recording (Double-Click = Reset Floor Shoe)</li>
    </ul>
  </div>

<script>
const JOINTS_21 = [
  "wrist",
  "thumb-metacarpal", "thumb-phalanx-proximal", "thumb-phalanx-distal", "thumb-tip",
  "index-finger-phalanx-proximal", "index-finger-phalanx-intermediate", "index-finger-phalanx-distal", "index-finger-tip",
  "middle-finger-phalanx-proximal", "middle-finger-phalanx-intermediate", "middle-finger-phalanx-distal", "middle-finger-tip",
  "ring-finger-phalanx-proximal", "ring-finger-phalanx-intermediate", "ring-finger-phalanx-distal", "ring-finger-tip",
  "pinky-finger-phalanx-proximal", "pinky-finger-phalanx-intermediate", "pinky-finger-phalanx-distal", "pinky-finger-tip"
];

const wsBadge = document.getElementById("wsBadge");
const xrBadge = document.getElementById("xrBadge");
const lcBadge = document.getElementById("lcBadge");
const rhBadge = document.getElementById("rhBadge");
const statusLog = document.getElementById("statusLog");
const btnStart = document.getElementById("btnStart");
const btnVib = document.getElementById("btnVib");

let ws = null;
let xrSession = null;
let xrRefSpace = null;
let gl = null;
let lastLeftGamepad = null;
let framesSent = 0;

function log(msg) { statusLog.textContent = msg; }

function pulseHaptic(intensity, durationMs) {
  const gp = lastLeftGamepad;
  if (!gp) return;
  const amp = Math.max(0.0, Math.min(1.0, intensity));
  const dur = Math.max(10, Math.min(400, durationMs));
  try {
    if (gp.hapticActuators && gp.hapticActuators.length > 0 && gp.hapticActuators[0].pulse) {
      gp.hapticActuators[0].pulse(amp, dur);
      return;
    }
    if (gp.vibrationActuator && gp.vibrationActuator.playEffect) {
      gp.vibrationActuator.playEffect("dual-rumble", {
        startDelay: 0, duration: dur, weakMagnitude: amp, strongMagnitude: amp
      });
    }
  } catch (e) {}
}

function connectWS() {
  const proto = location.protocol === "https:" ? "wss://" : "ws://";
  ws = new WebSocket(proto + location.host + "/ws");
  ws.onopen = () => {
    wsBadge.textContent = "WS: CONNECTED";
    wsBadge.className = "badge ok";
  };
  ws.onclose = () => {
    wsBadge.textContent = "WS: reconnecting...";
    wsBadge.className = "badge warn";
    setTimeout(connectWS, 1000);
  };
  ws.onerror = () => {};
  ws.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data);
      if (msg.type === "haptic") {
        pulseHaptic(msg.intensity ?? 0.5, msg.duration_ms ?? 40);
      }
    } catch (e) {}
  };
}
connectWS();

btnVib.onclick = () => pulseHaptic(0.8, 120);

function poseToArr(pose) {
  const p = pose.transform.position;
  const q = pose.transform.orientation;
  return {
    p: [+p.x.toFixed(5), +p.y.toFixed(5), +p.z.toFixed(5)],
    q: [+q.x.toFixed(5), +q.y.toFixed(5), +q.z.toFixed(5), +q.w.toFixed(5)]
  };
}

function onXRFrame(t, frame) {
  if (!xrSession) return;
  xrSession.requestAnimationFrame(onXRFrame);

  // Clear tiny WebGL framebuffer cleanly so XR compositor stays happy
  const layer = xrSession.renderState.baseLayer;
  if (gl && layer) {
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
  }

  const payload = { type: "xr_frame", ts_ms: Math.round(t) };

  const viewerPose = frame.getViewerPose(xrRefSpace);
  if (viewerPose) {
    payload.head = poseToArr(viewerPose);
  }

  let sawLeftCtrl = false;
  let sawRightHand = false;
  const srcList = [];
  const allSources = [];
  for (const s of (xrSession.inputSources || [])) allSources.push({ src: s, bucket: "input" });
  if (xrSession.trackedSources) {
    for (const s of xrSession.trackedSources) allSources.push({ src: s, bucket: "tracked" });
  }

  for (const item of allSources) {
    const src = item.src;
    if (framesSent % 20 === 0) {
      srcList.push({
        b: item.bucket,
        h: src.handedness || "none",
        hand: !!src.hand,
        gp: !!src.gamepad,
        prof: (src.profiles || []).slice(0, 2)
      });
    }

    // 1. Physical Left Quest 3 Controller (prefer inputSources, fallback to trackedSources)
    if (!sawLeftCtrl && src.handedness === "left" && !src.hand && (src.gamepad || src.gripSpace)) {
      const space = src.gripSpace || src.targetRaySpace;
      const gpPose = space ? frame.getPose(space, xrRefSpace) : null;
      if (gpPose) {
        sawLeftCtrl = true;
        if (src.gamepad) lastLeftGamepad = src.gamepad;
        const b = (src.gamepad && src.gamepad.buttons) ? src.gamepad.buttons : [];
        const ax = (src.gamepad && src.gamepad.axes) ? src.gamepad.axes : [];
        const bVal = (i) => (b[i] ? +b[i].value.toFixed(3) : 0.0);
        const bPrs = (i) => !!(b[i] && (b[i].pressed || b[i].value > 0.55));
        payload.left_ctrl = {
          ...poseToArr(gpPose),
          trigger_val: bVal(0),
          trigger: bPrs(0),
          grip_val: bVal(1),
          grip: bPrs(1),
          stick_btn: bPrs(3),
          x: bPrs(4),
          y: bPrs(5),
          stick_x: ax.length > 2 ? +ax[2].toFixed(3) : (ax.length > 0 ? +ax[0].toFixed(3) : 0.0),
          stick_y: ax.length > 3 ? +ax[3].toFixed(3) : (ax.length > 1 ? +ax[1].toFixed(3) : 0.0),
        };
      }
    }

    // 2. Right Bare Hand (WebXR hand-tracking from inputSources OR trackedSources)
    if (!sawRightHand && src.handedness === "right" && src.hand && frame.getJointPose) {
      const wristSpace = src.hand.get("wrist");
      const wristPose = wristSpace ? frame.getJointPose(wristSpace, xrRefSpace) : null;
      if (wristPose) {
        const pts = [];
        let ok = true;
        for (const jname of JOINTS_21) {
          const js = src.hand.get(jname);
          const jp = js ? frame.getJointPose(js, xrRefSpace) : null;
          if (!jp) { ok = false; break; }
          const tp = jp.transform.position;
          pts.push([+tp.x.toFixed(5), +tp.y.toFixed(5), +tp.z.toFixed(5)]);
        }
        if (ok && pts.length === 21) {
          sawRightHand = true;
          payload.right_hand = {
            ...poseToArr(wristPose),
            pts_world: pts,
          };
        }
      }
    }
  }

  if (srcList.length > 0 || framesSent % 20 === 0) {
    payload.sources = srcList;
    try {
      payload.enabled_features = xrSession.enabledFeatures ? Array.from(xrSession.enabledFeatures) : [];
    } catch (e) {}
  }

  if (ws && ws.readyState === WebSocket.OPEN && (payload.left_ctrl || payload.right_hand || payload.head || payload.sources)) {
    ws.send(JSON.stringify(payload));
    framesSent++;
  }

  if (framesSent % 15 === 0) {
    lcBadge.textContent = sawLeftCtrl ? "Left Controller: LIVE" : "Left Controller: wake/check battery";
    lcBadge.className = sawLeftCtrl ? "badge ok" : "badge warn";
    rhBadge.textContent = sawRightHand ? "Right Hand: LIVE" : "Right Hand: show bare hand";
    rhBadge.className = sawRightHand ? "badge ok" : "badge warn";
    if (srcList.length > 0) {
      log("Live XR sources: " + JSON.stringify(srcList));
    }
  }
}

async function startXR() {
  if (xrSession) {
    await xrSession.end();
    return;
  }
  if (!navigator.xr) {
    log("ERROR: navigator.xr unavailable! Open http://localhost:8766/ inside Meta Quest Browser.");
    return;
  }
  try {
    let mode = "immersive-ar";
    if (!(await navigator.xr.isSessionSupported("immersive-ar"))) {
      mode = "immersive-vr";
    }
    xrSession = await navigator.xr.requestSession(mode, {
      optionalFeatures: ["hand-tracking", "tracked-sources", "local-floor", "local"]
    });
    xrBadge.textContent = "XR: " + mode.toUpperCase();
    xrBadge.className = "badge ok";
    btnStart.textContent = "STOP TELEOP SESSION";
    btnStart.className = "active";

    const canvas = document.createElement("canvas");
    gl = canvas.getContext("webgl2", { xrCompatible: true }) || canvas.getContext("webgl", { xrCompatible: true });
    await xrSession.updateRenderState({ baseLayer: new XRWebGLLayer(xrSession, gl) });
    try {
      xrRefSpace = await xrSession.requestReferenceSpace("local-floor");
    } catch (e) {
      xrRefSpace = await xrSession.requestReferenceSpace("local");
    }
    xrSession.addEventListener("end", () => {
      xrSession = null;
      xrBadge.textContent = "XR: ended";
      xrBadge.className = "badge";
      btnStart.textContent = "START MULTIMODAL TELEOP (AR)";
      btnStart.className = "";
    });
    log("Multimodal WebXR LIVE! Hold Left Controller & keep Right Hand bare. Hang Quest 3 around your neck.");
    xrSession.requestAnimationFrame(onXRFrame);
  } catch (err) {
    log("WebXR start error: " + err);
  }
}

btnStart.onclick = startXR;
</script>
</body>
</html>
"""


class Quest3WebXRBridge:
  """Background HTTP+WebSocket server for Quest 3 Multimodal Controller + Hand + Haptics."""

  def __init__(self, *, host: str = "0.0.0.0", port: int = 8766, filter_preset: str = "balanced") -> None:
    self._host = str(host)
    self._port = int(port)
    self._filter_preset = filter_preset if filter_preset in FILTER_PRESETS else "balanced"

    self._lock = threading.Lock()
    self._stop_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._loop: asyncio.AbstractEventLoop | None = None
    self._active_ws: Any = None
    self._haptic_q: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=16)

    p = FILTER_PRESETS[self._filter_preset]
    # Physical Touch Plus controllers are IMU+optical fused at 1 kHz inside Quest 3:
    # use a crisp low-latency controller filter (no bare-hand sluggishness!) while keeping occlusion guards.
    self._lc_pos_flt = VectorOneEuroFilter(6.0, 3.5, 2.0)
    self._lc_rot_flt = SO3OneEuroFilter(6.5, 2.5, 2.0)
    self._lc_last_pos: np.ndarray | None = None
    self._lc_last_q: np.ndarray | None = None
    self._lc_last_ts: float | None = None
    self._lc_reacquire: list[tuple[np.ndarray, np.ndarray]] = []
    self._lc_ramp_until: float = 0.0

    self._rh_flt = Quest3PoseFilter(preset_name=self._filter_preset)
    self._lc_rates: list[float] = []
    self._rh_rates: list[float] = []

    self._server_running: bool = False
    self._client_connected: bool = False
    self._last_error: str = ""
    self._left_ctrl = LeftControllerState()
    self._right_hand = WebXRHandState()
    self._has_head: bool = False
    self._head_pos_flu = np.zeros(3, dtype=np.float64)
    self._head_rot_flu = np.eye(3, dtype=np.float64)
    self._total_rx_frames: int = 0
    self._last_sources: list[dict[str, Any]] = []
    self._enabled_features: list[str] = []

  def start(self) -> None:
    if self._thread is not None and self._thread.is_alive():
      return
    self._stop_event.clear()
    self._thread = threading.Thread(target=self._run_loop, daemon=True, name="quest3-webxr-srv")
    self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=1.5)
    self._thread = None
    with self._lock:
      self._server_running = False
      self._client_connected = False

  def set_filter_preset(self, preset_name: str) -> None:
    if preset_name not in FILTER_PRESETS:
      return
    lc_scale = {"light": 1.35, "balanced": 1.0, "heavy": 0.55}[preset_name]
    with self._lock:
      self._filter_preset = preset_name
      self._lc_pos_flt.min_cutoff_hz = 6.0 * lc_scale
      self._lc_pos_flt.beta = 3.5 * lc_scale
      self._lc_rot_flt.min_cutoff_hz = 6.5 * lc_scale
      self._lc_rot_flt.beta = 2.5 * lc_scale
      self._rh_flt.set_preset(preset_name)

  def send_haptic(self, intensity: float = 0.6, duration_ms: int = 45) -> None:
    """Queues a non-blocking real vibration pulse to the physical Left Quest 3 Controller."""
    msg = {
        "type": "haptic",
        "intensity": round(float(max(0.0, min(1.0, intensity))), 3),
        "duration_ms": int(max(10, min(350, duration_ms))),
    }
    try:
      self._haptic_q.put_nowait(msg)
    except queue.Full:
      pass

  def get_state(self) -> WebXRTelemetry:
    now = time.monotonic()
    with self._lock:
      lc = self._left_ctrl
      lc_fresh = lc.frame_count > 0 and (now - lc.last_frame_mono) < 0.50
      rh = self._right_hand
      rh_fresh = rh.frame_count > 0 and (now - rh.last_frame_mono) < 0.55

      lc_copy = LeftControllerState(
          connected=self._client_connected,
          active=lc_fresh,
          rx_hz=lc.rx_hz if lc_fresh else 0.0,
          frame_count=lc.frame_count,
          glitches_rejected=lc.glitches_rejected,
          track_state=lc.track_state if lc_fresh else ("LOST HOLD" if lc.frame_count > 0 else "WAITING"),
          last_frame_mono=lc.last_frame_mono,
          pos_flu=lc.pos_flu.copy(),
          rot_flu=lc.rot_flu.copy(),
          grip_val=lc.grip_val if lc_fresh else 0.0,
          grip_pressed=lc.grip_pressed if lc_fresh else False,
          trigger_val=lc.trigger_val if lc_fresh else 0.0,
          trigger_pressed=lc.trigger_pressed if lc_fresh else False,
          btn_x=lc.btn_x if lc_fresh else False,
          btn_y=lc.btn_y if lc_fresh else False,
          btn_stick=lc.btn_stick if lc_fresh else False,
          stick_x=lc.stick_x if lc_fresh else 0.0,
          stick_y=lc.stick_y if lc_fresh else 0.0,
      )
      rh_copy = WebXRHandState(
          active=rh_fresh,
          rx_hz=rh.rx_hz if rh_fresh else 0.0,
          frame_count=rh.frame_count,
          glitches_rejected=rh.glitches_rejected,
          confidence=rh.confidence if rh_fresh else 0.0,
          track_state=rh.track_state if rh_fresh else ("LOST HOLD" if rh.frame_count > 0 else "WAITING"),
          last_frame_mono=rh.last_frame_mono,
          wrist_pos_flu=rh.wrist_pos_flu.copy(),
          wrist_rot_flu=rh.wrist_rot_flu.copy(),
          landmarks_wrist_local=rh.landmarks_wrist_local.copy(),
          retargeted_sliders=list(rh.retargeted_sliders),
          finger_curls_rad=dict(rh.finger_curls_rad),
          pinch_dist_m=rh.pinch_dist_m,
      )
      return WebXRTelemetry(
          server_running=self._server_running,
          client_connected=self._client_connected,
          port=self._port,
          last_error=self._last_error,
          left_ctrl=lc_copy,
          right_hand=rh_copy,
          has_head_pose=self._has_head,
          head_pos_flu=self._head_pos_flu.copy(),
          head_rot_flu=self._head_rot_flu.copy(),
      )

  def _handle_xr_frame(self, msg: dict[str, Any]) -> None:
    now = time.monotonic()
    with self._lock:
      self._total_rx_frames += 1
      if isinstance(msg.get("sources"), list):
        self._last_sources = list(msg["sources"])
      if isinstance(msg.get("enabled_features"), list):
        self._enabled_features = [str(f) for f in msg["enabled_features"]]

    # 1. Head Pose
    head = msg.get("head")
    if isinstance(head, dict) and "p" in head and "q" in head:
      hp = xr_pos_to_flu(head["p"])
      hr = xr_quat_xyzw_to_flu_rot(head["q"])
      with self._lock:
        self._has_head = True
        self._head_pos_flu = hp
        self._head_rot_flu = hr

    # 2. Physical Left Quest 3 Touch Plus Controller
    lc_raw = msg.get("left_ctrl")
    if isinstance(lc_raw, dict) and "p" in lc_raw and "q" in lc_raw:
      raw_p = xr_pos_to_flu(lc_raw["p"])
      raw_r = xr_quat_xyzw_to_flu_rot(lc_raw["q"])
      raw_q = _rot_mat_to_quat_wxyz(raw_r)

      self._lc_rates.append(now)
      while self._lc_rates and self._lc_rates[0] < now - 1.0:
        self._lc_rates.pop(0)
      hz = float(len(self._lc_rates))

      with self._lock:
        p = FILTER_PRESETS[self._filter_preset]
        accepted = True
        ramping = False
        if self._lc_last_pos is None or self._lc_last_q is None or self._lc_last_ts is None:
          self._lc_pos_flt.reset(raw_p)
          self._lc_rot_flt.reset(raw_q)
          f_p, f_q = raw_p.copy(), raw_q.copy()
          self._lc_last_pos, self._lc_last_q, self._lc_last_ts = f_p.copy(), f_q.copy(), now
          t_state = "LOCKED"
        else:
          dt = max(1.0 / 240.0, now - self._lc_last_ts)
          if dt > 0.35:
            self._lc_ramp_until = now + p.reacquire_ramp_s
            self._lc_reacquire.clear()
          pos_jump = float(np.linalg.norm(raw_p - self._lc_last_pos))
          if dt <= 0.35 and pos_jump > p.max_jump_m * 1.4:
            if self._lc_reacquire and float(np.linalg.norm(raw_p - self._lc_reacquire[-1][0])) < 0.04:
              self._lc_reacquire.append((raw_p.copy(), raw_q.copy()))
            else:
              self._lc_reacquire = [(raw_p.copy(), raw_q.copy())]
            if len(self._lc_reacquire) < p.reacquire_frames:
              accepted = False
              self._left_ctrl.glitches_rejected += 1
              t_state = "GLITCH HOLD"
            else:
              self._lc_reacquire.clear()
              self._lc_ramp_until = now + p.reacquire_ramp_s
          else:
            self._lc_reacquire.clear()

          if accepted:
            ramping = now < self._lc_ramp_until
            dt_f = min(dt, 1.0 / 30.0)
            max_v = 1.20 if ramping else 3.20
            max_w = math.radians(260.0 if ramping else 720.0)
            f_p = self._lc_pos_flt.filter(raw_p, dt_f, deadband=0.0005, max_speed=max_v)
            f_q = self._lc_rot_flt.filter(raw_q, dt_f, deadband_rad=math.radians(0.25), max_ang_vel_rps=max_w)
            self._lc_last_pos, self._lc_last_q, self._lc_last_ts = f_p.copy(), f_q.copy(), now
            t_state = "REACQUIRING" if ramping else "LOCKED"
          else:
            f_p, f_q = self._lc_last_pos.copy(), self._lc_last_q.copy()

        lc = self._left_ctrl
        lc.rx_hz = hz
        lc.frame_count += 1
        lc.last_frame_mono = now
        lc.track_state = t_state
        if accepted:
          lc.pos_flu = f_p
          lc.rot_flu = _quat_wxyz_to_rot_mat(f_q)
        # Always update physical buttons instantaneously (zero filter lag on buttons!)
        lc.grip_val = float(lc_raw.get("grip_val", 0.0))
        lc.grip_pressed = bool(lc_raw.get("grip", False))
        lc.trigger_val = float(lc_raw.get("trigger_val", 0.0))
        lc.trigger_pressed = bool(lc_raw.get("trigger", False))
        lc.btn_x = bool(lc_raw.get("x", False))
        lc.btn_y = bool(lc_raw.get("y", False))
        lc.btn_stick = bool(lc_raw.get("stick_btn", False))
        lc.stick_x = float(lc_raw.get("stick_x", 0.0))
        lc.stick_y = float(lc_raw.get("stick_y", 0.0))

    # 3. Right Bare Hand (21 canonical joints from WebXR hand-tracking)
    rh_raw = msg.get("right_hand")
    if isinstance(rh_raw, dict) and "p" in rh_raw and "q" in rh_raw and len(rh_raw.get("pts_world", [])) == 21:
      wp_flu = xr_pos_to_flu(rh_raw["p"])
      wr_flu = xr_quat_xyzw_to_flu_rot(rh_raw["q"])
      pts_w_flu = np.array([xr_pos_to_flu(pt) for pt in rh_raw["pts_world"]], dtype=np.float64)
      pts_local = (pts_w_flu - wp_flu[None, :]) @ wr_flu
      sliders_raw, curl_sums, pinch_d = retarget_points21_to_aero_sliders(pts_local)

      self._rh_rates.append(now)
      while self._rh_rates and self._rh_rates[0] < now - 1.0:
        self._rh_rates.pop(0)
      hz_r = float(len(self._rh_rates))

      with self._lock:
        accepted, f_pos, f_rot, f_sl = self._rh_flt.update(
            now=now,
            raw_pos_flu=wp_flu,
            raw_rot_flu=wr_flu,
            raw_landmarks_local=pts_local,
            raw_sliders=sliders_raw,
        )
        rh = self._right_hand
        rh.rx_hz = hz_r
        rh.frame_count += 1
        rh.glitches_rejected = self._rh_flt.glitches_rejected
        rh.confidence = self._rh_flt.confidence
        rh.track_state = self._rh_flt.track_state
        rh.last_frame_mono = now
        if accepted:
          rh.wrist_pos_flu = f_pos
          rh.wrist_rot_flu = f_rot
          rh.landmarks_wrist_local = pts_local
          rh.retargeted_sliders = f_sl
          rh.finger_curls_rad = curl_sums
          rh.pinch_dist_m = pinch_d

  def _run_loop(self) -> None:
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    self._loop = loop
    try:
      loop.run_until_complete(self._serve_async())
    except Exception as exc:
      if not self._stop_event.is_set():
        with self._lock:
          self._last_error = str(exc)[:120]
    finally:
      with self._lock:
        self._server_running = False
        self._client_connected = False
      try:
        loop.close()
      except Exception:
        pass

  async def _serve_async(self) -> None:
    html_bytes = WEBXR_CLIENT_HTML.encode("utf-8")

    def process_request(connection: Any, request: Any) -> Response | None:
      del connection
      path_only = request.path.split("?", 1)[0]
      if path_only in ("/", "/index.html"):
        return Response(
            http.HTTPStatus.OK,
            "OK",
            Headers([("Content-Type", "text/html; charset=utf-8"), ("Cache-Control", "no-store")]),
            html_bytes,
        )
      if path_only == "/health":
        return Response(
            http.HTTPStatus.OK,
            "OK",
            Headers([("Content-Type", "application/json")]),
            b'{"ok":true}',
        )
      if path_only == "/debug":
        st = self.get_state()
        with self._lock:
          dbg = {
              "server_running": st.server_running,
              "client_connected": st.client_connected,
              "total_rx_frames": self._total_rx_frames,
              "has_head": st.has_head_pose,
              "enabled_features": self._enabled_features,
              "last_sources": self._last_sources,
              "left_ctrl": {
                  "active": st.left_ctrl.active,
                  "rx_hz": round(st.left_ctrl.rx_hz, 1),
                  "frames": st.left_ctrl.frame_count,
                  "state": st.left_ctrl.track_state,
                  "grip": st.left_ctrl.grip_pressed,
                  "trigger": st.left_ctrl.trigger_pressed,
                  "x": st.left_ctrl.btn_x,
                  "y": st.left_ctrl.btn_y,
              },
              "right_hand": {
                  "active": st.right_hand.active,
                  "rx_hz": round(st.right_hand.rx_hz, 1),
                  "frames": st.right_hand.frame_count,
                  "state": st.right_hand.track_state,
              },
          }
        return Response(
            http.HTTPStatus.OK,
            "OK",
            Headers([("Content-Type", "application/json"), ("Cache-Control", "no-store")]),
            json.dumps(dbg).encode("utf-8"),
        )
      return None

    async def handler(websocket: Any) -> None:
      with self._lock:
        self._client_connected = True
        self._active_ws = websocket
        self._last_error = ""

      async def haptic_pump() -> None:
        while not self._stop_event.is_set():
          try:
            pkt = self._haptic_q.get_nowait()
            await websocket.send(json.dumps(pkt))
          except queue.Empty:
            await asyncio.sleep(0.015)
          except Exception:
            return

      pump_task = asyncio.create_task(haptic_pump())
      try:
        async for raw in websocket:
          if self._stop_event.is_set():
            break
          try:
            msg = json.loads(raw)
            if msg.get("type") == "xr_frame":
              self._handle_xr_frame(msg)
          except Exception:
            continue
      finally:
        pump_task.cancel()
        with self._lock:
          if self._active_ws is websocket:
            self._active_ws = None
            self._client_connected = False

    async with serve(
        handler,
        self._host,
        self._port,
        process_request=process_request,
        ping_interval=10,
        ping_timeout=10,
    ):
      with self._lock:
        self._server_running = True
        self._last_error = ""
      while not self._stop_event.is_set():
        await asyncio.sleep(0.1)
