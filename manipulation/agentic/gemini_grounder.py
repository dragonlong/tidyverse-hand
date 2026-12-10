"""Gemini Multimodal Executor / Grounder for DragonBot V0.3 Closed-Loop Agentic Pipeline.

Implements `VLMGrounderProtocol` (and extended Gate 1 / Gate 2 / Gate 4 / Gate 5 visual
grounding hooks) using Google Gemini (`gemini-2.5-flash` or `gemini-robotics-er-1.5-preview`).

Design goals for real-world DragonBot V0.3 deployment:
  1. **Zero hard extra dependencies:** Uses `google-genai` SDK if installed, otherwise falls
     back seamlessly to Python stdlib `urllib.request` against the official Gemini REST API
     (`generativelanguage.googleapis.com/v1beta/models/{model}:generateContent`).
  2. **Gate-boundary execution ONLY (0.3-1 Hz, ~4-5 calls/episode):** Never sits inside the
     20 Hz tactile admittance or CollisionGuard safety loop; slow API latency or offline
     network gracefully degrades to deterministic RGB-D geometry with 0 safety impact.
  3. **Native Gemini 2D Spatial Pointing (`[y, x]` in `0..1000`):** Eliminates the need for
     heavy local SAM + GroundingDINO models — Gemini's 2D points/boxes lift directly to
     millimeter 3D coordinates via calibrated D455/D435 depth inside `PerceptionAgent`.
  4. **Structured JSON + Full Audit Log:** Every call requests `responseMimeType: application/json`,
     compresses thumbnails to `<= 480 px` JPEG, and records latency + decision in `call_history`.
"""

from __future__ import annotations

import base64
from dataclasses import asdict, dataclass, field
import io
import json
import os
from pathlib import Path
import re
import tempfile
import time
from typing import Any, Callable, Optional
import urllib.error
import urllib.request

import numpy as np
from PIL import Image, ImageDraw


DEFAULT_GEMINI_MODEL = "gemini-2.5-flash"
GEMINI_REST_ENDPOINT = "https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"


@dataclass
class GeminiCallRecord:
  """Compact audit record of one Gemini Executor call (saved in `gate_log.json`)."""

  gate: str
  model: str
  latency_ms: float
  ok: bool
  parsed: dict[str, Any] = field(default_factory=dict)
  error: str = ""
  prompt_chars: int = 0
  image_bytes: int = 0

  def to_dict(self) -> dict[str, Any]:
    return asdict(self)


def _encode_rgb_jpeg(
    rgb: np.ndarray,
    max_width: int = 480,
    quality: int = 80,
) -> bytes:
  """Resizes and JPEG-encodes an `(H, W, 3)` uint8 RGB image for fast low-latency Gemini calls."""
  im = Image.fromarray(np.asarray(rgb, dtype=np.uint8))
  w, h = im.size
  if w > max_width:
    nh = max(1, int(round(h * (max_width / float(w)))))
    im = im.resize((max_width, nh), Image.Resampling.BILINEAR)
  buf = io.BytesIO()
  im.save(buf, format="JPEG", quality=quality)
  return buf.getvalue()


def _annotate_cluster_badges(
    rgb: np.ndarray,
    cluster_summaries: list[dict[str, Any]],
) -> np.ndarray:
  """Draws numbered `[0]`, `[1]`, ... badges on RGB when `uv` pixel coords are present."""
  has_uv = any("uv" in c and c["uv"] is not None for c in cluster_summaries)
  if not has_uv:
    return rgb
  im = Image.fromarray(np.asarray(rgb, dtype=np.uint8)).copy()
  dr = ImageDraw.Draw(im)
  h_im, w_im = rgb.shape[:2]
  colors = ((45, 255, 120), (80, 195, 255), (255, 200, 60), (255, 110, 160), (200, 150, 255))
  for c in cluster_summaries:
    uv = c.get("uv")
    if uv is None:
      continue
    cid = int(c.get("id", 0))
    u, v = int(round(float(uv[0]))), int(round(float(uv[1])))
    if not (0 <= u < w_im and 0 <= v < h_im):
      continue
    col = colors[cid % len(colors)]
    dr.ellipse([u - 14, v - 14, u + 14, v + 14], outline=col, width=3)
    bx, by = max(2, min(w_im - 34, u - 14)), max(2, v - 32)
    dr.rectangle([bx, by, bx + 30, by + 16], fill=(16, 20, 28), outline=col, width=1)
    dr.text((bx + 5, by + 2), f"[{cid}]", fill=col)
  return np.asarray(im, dtype=np.uint8)


def _extract_json_object(text: str) -> Optional[dict[str, Any]]:
  """Robustly parses a JSON object from raw Gemini text (strips optional ```json fences)."""
  if not text:
    return None
  s = text.strip()
  m = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", s, flags=re.DOTALL)
  if m:
    s = m.group(1).strip()
  else:
    i0 = s.find("{")
    i1 = s.rfind("}")
    if i0 >= 0 and i1 > i0:
      s = s[i0 : i1 + 1]
  try:
    obj = json.loads(s)
    return obj if isinstance(obj, dict) else None
  except Exception:
    return None


class GeminiExecutorGrounder:
  """Multimodal Gemini Executor backend for DragonBot V0.3's 5-Gate Closed-Loop Pipeline.

  Supports:
    - Gate 1 (`select_target_cluster`, `ground_target_2d`): Open-vocabulary target selection
      in clutter & native 2D spatial pointing (`[y, x]` in `0..1000`) for dark/novel objects.
    - Gate 2 (`verify_pregrasp_alignment`): Visual close-up sanity check on `wrist_cam`.
    - Gate 4 (`verify_lift_visually`): Before/after visual lift check on `base_cam`/`head_cam`.
    - Gate 5 (`select_shelf_partner`): Left/right shoe pair matching & open adjacent slot
      selection on multi-layer shoe racks.

  Parameters
  ----------
  model : str
      Gemini model ID (e.g., `"gemini-2.5-flash"` or `"gemini-robotics-er-1.5-preview"`).
  api_key : Optional[str]
      Gemini API key. Defaults to `os.environ.get("GEMINI_API_KEY")` or `GOOGLE_API_KEY`.
      If empty/unset and `transport_fn` is None, all methods safely return `None` so offline
      simulations fall back cleanly to deterministic RGB-D geometry.
  timeout_s : float
      Per-call HTTP timeout (default `8.0 s`).
  max_image_width : int
      Max width for JPEG compression (default `480 px` -> ~25-45 KB, fast upload).
  enable_gate2_vlm : bool
      Whether to invoke Gemini for optional Gate 2 close-up visual check (default False for speed).
  enable_gate4_vlm : bool
      Whether to invoke Gemini for optional Gate 4 visual lift check when ambiguous (default True).
  transport_fn : Optional[Callable[[str, list[bytes], float], str]]
      Optional injectable transport `(prompt, jpeg_list, timeout_s) -> raw_json_text` for
      100% deterministic offline unit testing without network calls.
  """

  def __init__(
      self,
      model: str = DEFAULT_GEMINI_MODEL,
      api_key: Optional[str] = None,
      timeout_s: float = 8.0,
      max_image_width: int = 480,
      enable_gate2_vlm: bool = False,
      enable_gate4_vlm: bool = True,
      transport_fn: Optional[Callable[[str, list[bytes], float], str]] = None,
  ) -> None:
    self.model = str(model)
    self.api_key = (
        api_key
        if api_key is not None
        else (os.environ.get("GEMINI_API_KEY") or os.environ.get("GOOGLE_API_KEY") or "")
    )
    self.timeout_s = float(timeout_s)
    self.max_image_width = int(max_image_width)
    self.enable_gate2_vlm = bool(enable_gate2_vlm)
    self.enable_gate4_vlm = bool(enable_gate4_vlm)
    self._transport_fn = transport_fn
    self.call_history: list[GeminiCallRecord] = []

    # Optionally initialize official google-genai client if installed & API key is set
    self._genai_client: Any = None
    if self._transport_fn is None and self.api_key:
      try:
        from google import genai  # type: ignore

        self._genai_client = genai.Client(api_key=self.api_key)
      except Exception:
        self._genai_client = None

  @property
  def is_configured(self) -> bool:
    return bool(self._transport_fn is not None or self.api_key)

  def reset_history(self) -> None:
    self.call_history = []

  def _call_gemini_json(
      self,
      gate: str,
      prompt: str,
      images_rgb: list[np.ndarray],
  ) -> Optional[dict[str, Any]]:
    """Executes one structured-JSON multimodal call and logs latency/result."""
    if not self.is_configured:
      return None

    jpegs = [_encode_rgb_jpeg(im, max_width=self.max_image_width) for im in images_rgb]
    total_bytes = sum(len(b) for b in jpegs)
    t0 = time.monotonic()

    try:
      if self._transport_fn is not None:
        raw_text = self._transport_fn(prompt, jpegs, self.timeout_s)
      elif self._genai_client is not None:
        from google.genai import types  # type: ignore

        parts: list[Any] = [types.Part.from_text(text=prompt)]
        for jb in jpegs:
          parts.append(types.Part.from_bytes(data=jb, mime_type="image/jpeg"))
        resp = self._genai_client.models.generate_content(
            model=self.model,
            contents=parts,
            config=types.GenerateContentConfig(
                temperature=0.0,
                response_mime_type="application/json",
            ),
        )
        raw_text = getattr(resp, "text", "") or ""
      else:
        raw_text = self._call_rest_api(prompt, jpegs)

      parsed = _extract_json_object(raw_text)
      dt_ms = (time.monotonic() - t0) * 1000.0
      self.call_history.append(
          GeminiCallRecord(
              gate=gate,
              model=self.model,
              latency_ms=round(dt_ms, 1),
              ok=parsed is not None,
              parsed=parsed or {},
              error="" if parsed is not None else "invalid_json_response",
              prompt_chars=len(prompt),
              image_bytes=total_bytes,
          )
      )
      return parsed
    except Exception as exc:
      dt_ms = (time.monotonic() - t0) * 1000.0
      self.call_history.append(
          GeminiCallRecord(
              gate=gate,
              model=self.model,
              latency_ms=round(dt_ms, 1),
              ok=False,
              error=f"{type(exc).__name__}: {exc}"[:160],
              prompt_chars=len(prompt),
              image_bytes=total_bytes,
          )
      )
      return None

  def _call_rest_api(self, prompt: str, jpegs: list[bytes]) -> str:
    """Zero-dependency Python stdlib HTTPS call to Gemini `generateContent` REST endpoint."""
    url = GEMINI_REST_ENDPOINT.format(model=self.model) + f"?key={self.api_key}"
    parts: list[dict[str, Any]] = [{"text": prompt}]
    for jb in jpegs:
      parts.append({
          "inline_data": {
              "mime_type": "image/jpeg",
              "data": base64.b64encode(jb).decode("ascii"),
          }
      })
    body = {
        "contents": [{"role": "user", "parts": parts}],
        "generationConfig": {
            "temperature": 0.0,
            "responseMimeType": "application/json",
        },
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
      data = json.loads(resp.read().decode("utf-8"))
    cands = data.get("candidates") or []
    if not cands:
      return ""
    c_parts = (cands[0].get("content") or {}).get("parts") or []
    return "".join(str(p.get("text", "")) for p in c_parts if isinstance(p, dict))

  # -------------------------------------------------------------------------
  # Gate 1: Clutter Target Selection & Open-Vocabulary 2D Point Grounding
  # -------------------------------------------------------------------------

  def select_target_cluster(
      self,
      instruction: str,
      rgb_frames: dict[str, np.ndarray],
      cluster_summaries: list[dict[str, Any]],
  ) -> Optional[int]:
    """Selects which 3D cluster ID matches `instruction` using Gemini visual grounding."""
    if not cluster_summaries or not self.is_configured:
      return None

    imgs: list[np.ndarray] = []
    cam_order = []
    for cname in ("wrist_cam", "head_cam", "base_cam"):
      if cname in rgb_frames:
        img = rgb_frames[cname]
        if cname in ("wrist_cam", "head_cam"):
          img = _annotate_cluster_badges(img, cluster_summaries)
        imgs.append(img)
        cam_order.append(cname)
        if len(imgs) >= 2:
          break
    if not imgs:
      return None

    clean_summaries = [
        {k: v for k, v in c.items() if k != "uv"} for c in cluster_summaries
    ]
    prompt = (
        "You are DragonBot V0.3's Gate-1 visual grounder.\n"
        f"User task: {instruction}\n"
        f"Attached camera views (in order): {cam_order}.\n"
        f"Detected 3D object clusters (annotated with [id] badges when visible): {json.dumps(clean_summaries)}\n"
        "Pick the single cluster id that best matches the user's target object (strictly ignoring any distractor). "
        "Return strict JSON: {\"cluster_id\": <int>, \"confidence\": <0..1>, \"reason\": \"<short>\"}"
    )
    res = self._call_gemini_json("G1_select_cluster", prompt, imgs)
    if not res or "cluster_id" not in res:
      return None
    try:
      cid = int(res["cluster_id"])
      conf = float(res.get("confidence", 0.8))
      if conf >= 0.45 and 0 <= cid < len(cluster_summaries):
        return cid
    except Exception:
      return None
    return None

  def ground_target_2d(
      self,
      instruction: str,
      rgb: np.ndarray,
      camera_name: str = "head_cam",
  ) -> Optional[tuple[float, float]]:
    """Asks Gemini for a native 2D spatial point `[y, x]` (0..1000) -> pixel `(u, v)` on target."""
    if not self.is_configured:
      return None
    prompt = (
        "You are DragonBot V0.3's spatial pointer.\n"
        f"Camera: {camera_name}. Task: {instruction}\n"
        "Locate the center of the target object to grasp in normalized image coordinates [y, x] where 0..1000 spans top..bottom and left..right. "
        "Return strict JSON: {\"found\": true|false, \"point_yx\": [y, x], \"label\": \"<short>\", \"confidence\": <0..1>}"
    )
    res = self._call_gemini_json("G1_ground_2d", prompt, [rgb])
    if not res or not res.get("found", False):
      return None
    pt = res.get("point_yx")
    if not isinstance(pt, (list, tuple)) or len(pt) != 2:
      return None
    try:
      yn = float(np.clip(float(pt[0]), 0.0, 1000.0)) / 1000.0
      xn = float(np.clip(float(pt[1]), 0.0, 1000.0)) / 1000.0
      h_im, w_im = rgb.shape[:2]
      return (xn * w_im, yn * h_im)
    except Exception:
      return None

  # -------------------------------------------------------------------------
  # Gate 2: Optional Close-Up Pre-Grasp Visual Sanity Check
  # -------------------------------------------------------------------------

  def verify_pregrasp_alignment(
      self,
      wrist_rgb: np.ndarray,
      instruction: str,
      align_delta: Optional[dict[str, float]] = None,
  ) -> Optional[dict[str, Any]]:
    """Optional Gate 2 visual check on close-up `wrist_cam` before descending."""
    if not self.is_configured or not self.enable_gate2_vlm:
      return None
    prompt = (
        "You are DragonBot V0.3's Gate-2 close-up pre-grasp verifier looking through the wrist D435 camera.\n"
        f"Task: {instruction}. Depth alignment delta: {json.dumps(align_delta or {})}.\n"
        "Check if the target object is well centered for grasp without hitting an obstacle. "
        "Return strict JSON: {\"aligned\": true|false, \"nudge_hint\": \"ok|left|right|fwd|back\", \"confidence\": <0..1>, \"reason\": \"<short>\"}"
    )
    return self._call_gemini_json("G2_verify_align", prompt, [wrist_rgb])

  # -------------------------------------------------------------------------
  # Gate 4: Visual Micro-Lift Verification (Before vs. After)
  # -------------------------------------------------------------------------

  def verify_lift_visually(
      self,
      before_rgb: np.ndarray,
      after_rgb: np.ndarray,
      instruction: str,
      tactile_summary: Optional[dict[str, Any]] = None,
      after_wrist_rgb: Optional[np.ndarray] = None,
  ) -> Optional[bool]:
    """Asks Gemini to compare BEFORE vs AFTER 4.5 cm micro-lift frames to confirm lift."""
    if not self.is_configured or not self.enable_gate4_vlm:
      return None
    imgs: list[np.ndarray] = [before_rgb, after_rgb]
    img_desc = (
        "Image 1 is BEFORE micro-lift (base_cam, fingers closed on floor). "
        "Image 2 is AFTER lifting the hand +4.5 cm (base_cam)."
    )
    if after_wrist_rgb is not None:
      imgs.append(after_wrist_rgb)
      img_desc += " Image 3 is AFTER lifting +4.5 cm (close-up wrist_cam)."
    prompt = (
        "You are DragonBot V0.3's Gate-4 test-lift verifier.\n"
        f"Task: {instruction}. Tactile readout: {json.dumps(tactile_summary or {})}.\n"
        f"{img_desc}\n"
        "Did the target object clearly lift off the floor with the hand, or did it slip and stay on the floor? "
        "Return strict JSON: {\"lifted\": true|false, \"confidence\": <0..1>, \"reason\": \"<short>\"}"
    )
    res = self._call_gemini_json("G4_verify_lift", prompt, imgs)
    if not res or "lifted" not in res:
      return None
    if float(res.get("confidence", 0.0)) < 0.60:
      return None
    return bool(res["lifted"])

  # -------------------------------------------------------------------------
  # Gate 5: Shelf Partner Shoe Pair Matching & Open Slot Selection
  # -------------------------------------------------------------------------

  def select_shelf_partner(
      self,
      head_rgb: np.ndarray,
      held_description: str,
      partner_candidates: list[dict[str, Any]],
  ) -> Optional[dict[str, Any]]:
    """Selects which shoe on Layer 2 is the matching partner and which side (`right`/`left`) is open."""
    if not self.is_configured or not partner_candidates:
      return None
    ann = _annotate_cluster_badges(head_rgb, partner_candidates)
    clean = [{k: v for k, v in c.items() if k != "uv"} for c in partner_candidates]
    prompt = (
        "You are DragonBot V0.3's Gate-5 shelf-arrangement executive.\n"
        f"Held shoe: {held_description}\n"
        f"Candidate shoes detected on the shelf (marked [id] on the image): {json.dumps(clean)}\n"
        "Choose the matching partner shoe id and whether the open adjacent slot is to its 'right' (+X) or 'left' (-X). "
        "Return strict JSON: {\"partner_id\": <int>, \"slot_side\": \"right|left\", \"confidence\": <0..1>, \"reason\": \"<short>\"}"
    )
    res = self._call_gemini_json("G5_select_partner", prompt, [ann])
    if not res or "partner_id" not in res:
      return None
    try:
      pid = int(res["partner_id"])
      if 0 <= pid < len(partner_candidates):
        return {
            "partner_id": pid,
            "slot_side": str(res.get("slot_side", "right")),
            "confidence": float(res.get("confidence", 0.8)),
            "reason": str(res.get("reason", "")),
        }
    except Exception:
      return None
    return None


# ---------------------------------------------------------------------------
# Subagent-First Transports (Use Antigravity / Gemini Plan — Zero API Key)
# ---------------------------------------------------------------------------


def make_file_bridge_transport(
    bridge_dir: str | Path,
    poll_interval_s: float = 0.25,
    wait_timeout_s: float = 120.0,
) -> Callable[[str, list[bytes], float], str]:
  """Creates a file-bridge `transport_fn` so a live Antigravity subagent drives each Gate.

  At each Gate call, writes `req_<seq>_img_<k>.jpg` and `req_<seq>.json` into `bridge_dir`,
  then polls until `resp_<seq>.json` (raw JSON text) appears. Enables live closed-loop
  subagent testing inside Antigravity using your Gemini plan directly (zero API key needed).
  """
  bdir = Path(bridge_dir)
  bdir.mkdir(parents=True, exist_ok=True)
  seq = [0]

  def _transport(prompt: str, jpegs: list[bytes], timeout_s: float) -> str:
    idx = seq[0]
    seq[0] += 1
    img_paths: list[str] = []
    for k, jb in enumerate(jpegs):
      ip = bdir / f"req_{idx:03d}_img_{k}.jpg"
      ip.write_bytes(jb)
      img_paths.append(str(ip.resolve()))
    resp_path = bdir / f"resp_{idx:03d}.json"
    if resp_path.exists():
      resp_path.unlink()
    req_path = bdir / f"req_{idx:03d}.json"
    req_path.write_text(
        json.dumps(
            {
                "seq": idx,
                "prompt": prompt,
                "image_paths": img_paths,
                "response_path": str(resp_path.resolve()),
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    deadline = time.monotonic() + max(float(timeout_s), float(wait_timeout_s))
    while time.monotonic() < deadline:
      if resp_path.exists():
        txt = resp_path.read_text(encoding="utf-8").strip()
        if txt:
          return txt
      time.sleep(poll_interval_s)
    raise TimeoutError(f"Subagent file-bridge timed out waiting for {resp_path}")

  return _transport


def make_antigravity_sdk_transport(
    system_instructions: str = (
        "You are DragonBot V0.3's multimodal visual grounder. "
        "Inspect ONLY the provided image file paths via read_file and return strict valid JSON."
    ),
) -> Callable[[str, list[bytes], float], str]:
  """Creates a `transport_fn` backed by the official Antigravity Python SDK (`google-antigravity`).

  Uses your active Antigravity / Gemini plan directly without managing a separate REST API key.
  Install with: `pip install google-antigravity`.
  """
  def _transport(prompt: str, jpegs: list[bytes], timeout_s: float) -> str:
    import asyncio
    try:
      from google.antigravity import Agent, LocalAgentConfig  # type: ignore
    except ImportError as exc:
      raise RuntimeError(
          "Antigravity Python SDK not installed. Run `pip install google-antigravity`, "
          "or use `--vlm subagent` inside an Antigravity session."
      ) from exc

    async def _run_once(img_paths: list[str]) -> str:
      cfg = LocalAgentConfig(system_instructions=system_instructions)
      img_lines = "\n".join(f"  - Image {i + 1}: {p}" for i, p in enumerate(img_paths))
      full_prompt = (
          f"Use read_file to inspect these camera images:\n{img_lines}\n\n"
          f"{prompt}\nReturn ONLY valid JSON."
      )
      async with Agent(cfg) as agent:
        resp = await agent.chat(full_prompt)
        chunks: list[str] = []
        async for tok in resp:
          chunks.append(str(tok))
        return "".join(chunks)

    with tempfile.TemporaryDirectory(prefix="dragonbot_agy_vlm_") as td:
      img_paths: list[str] = []
      for k, jb in enumerate(jpegs):
        ip = Path(td) / f"cam_{k}.jpg"
        ip.write_bytes(jb)
        img_paths.append(str(ip))
      return asyncio.run(asyncio.wait_for(_run_once(img_paths), timeout=max(float(timeout_s), 20.0)))

  return _transport
