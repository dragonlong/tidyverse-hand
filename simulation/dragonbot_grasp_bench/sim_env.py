"""Close-to-Real MuJoCo Environment (`SimDragonbotEnv`) implementing `DragonbotManipEnv`.

Uses the exact calibrated `simulation/dragonbot/dragonbot.xml` without forking kinematics
or camera extrinsics, adds speckled garage epoxy floor + randomized realistic objects
(PET bottles, hollow-collar running shoes, reference box), calibrated Aero Hand spring +
contact current + bridge debounce latch physics, noisy RGB-D camera rendering (NO oracle
poses exposed to policies!), automated G1-G5 grading, and multi-view MP4 video recording.
"""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
from typing import Any, Optional

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from manipulation.api import (
    ARM_POSES,
    Action,
    CameraFrame,
    HAND_OPEN_SLIDERS,
    HEAD_FIXED_DOWN_RAD,
    HEAD_MAX_VEL_RAD_S,
    HeadMode,
    Observation,
    RobotVersion,
    StepInfo,
    camera_pose_opencv_in_base,
    clamp_hand_sliders,
    clamp_head_pan_tilt,
    find_hand_actuator_ids,
    find_head_actuator_ids,
    find_head_qpos_ids,
    get_dragonbot_xml,
    hand_q16_to_sliders,
    load_empty_current_model,
    plan_unfold_waypoints,
)
from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard
from simulation.dragonbot_grasp_bench.assets import (
    ObjectState,
    add_benchmark_object_to_spec,
    get_object_spec,
)
from simulation.dragonbot_grasp_bench.grader import EpisodeGrader, GradeReport
from simulation.dragonbot_grasp_bench.hand_physics import (
    HARDWARE_REGIMES,
    AeroHandSimModel,
    HardwareRegime,
    configure_hand_contacts,
    sliders_to_mj_hand_ctrl,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
EPOXY_TEX_PATH = REPO_ROOT / "simulation" / "garage_digital_twin" / "assets" / "epoxy_floor.png"

# Verified floor sweet spot from simulation/dragonbot_workspace/workspace_cache.json
SWEET_SPOT_X = (0.54, 0.70)
SWEET_SPOT_Y = (-0.14, 0.14)
EXTENDED_X = (0.48, 0.73)
EXTENDED_Y = (-0.20, 0.20)

# Exact calibrated intrinsics from config/cameras.yaml (640x480)
CAMERA_INTRINSICS: dict[str, dict[str, float]] = {
    "head_cam":  {"w": 640, "h": 480, "fx": 384.4140, "fy": 383.8236, "cx": 325.0288, "cy": 240.0734},
    "wrist_cam": {"w": 640, "h": 480, "fx": 609.4088, "fy": 609.6086, "cx": 324.2021, "cy": 247.8437},
    "base_cam":  {"w": 640, "h": 480, "fx": 507.8085, "fy": 507.9013, "cx": 334.1148, "cy": 238.4177},
}


def _cam_K_for_mj_fovy(fovy_deg: float, w: int = 640, h: int = 480) -> np.ndarray:
  """Computes exact pinhole K matching MuJoCo's symmetric perspective projection."""
  fy = 0.5 * h / math.tan(0.5 * math.radians(fovy_deg))
  fx = fy
  return np.array([[fx, 0.0, 0.5 * w], [0.0, fy, 0.5 * h], [0.0, 0.0, 1.0]], dtype=np.float64)


class SimDragonbotEnv:
  """Verifiable Close-to-Real MuJoCo Grasp Benchmark implementing `DragonbotManipEnv`."""

  def __init__(
      self,
      obj_name: str = "bottle_520g",
      obj_state: ObjectState = "upright",
      regime: str | HardwareRegime = "bare_1500",
      seed: int = 0,
      spawn_xy: Optional[tuple[float, float]] = None,
      spawn_yaw_rad: Optional[float] = None,
      extended_reach: bool = False,
      max_yam_vel: float = 0.22,
      floor_clearance_m: float = 0.005,
      self_margin_m: float = 0.015,
      sensor_noise: bool = True,
      record_video_path: Optional[Path] = None,
      video_fps: int = 10,
      render_res: tuple[int, int] = (640, 480),
      robot_version: RobotVersion = "v02",
      head_mode: HeadMode = "active",
      initial_head_pan_tilt_rad: Optional[np.ndarray] = None,
      clutter_objects: Optional[list[dict[str, Any]]] = None,
      initial_loc_bias_xy_m: tuple[float, float] = (0.0, 0.0),
      transparent_depth_dropout_prob: float = 0.0,
      mid_approach_shift: Optional[dict[str, Any]] = None,
      custom_task_instruction: Optional[str] = None,
      shelf_pair_mode: bool = False,
      shelf_asset: str = "synthetic",
      shelf_tier: int = 2,
      rack_pos: Optional[tuple[float, float, float]] = None,
      partner_xy: Optional[tuple[float, float]] = None,
      partner_yaw_rad: Optional[float] = None,
      allow_base: bool = False,
      max_base_lin_vel: float = 0.15,
      max_base_ang_vel: float = 0.45,
      initial_base_pose: Optional[tuple[float, float, float]] = None,
      base_arena_xy: tuple[tuple[float, float], tuple[float, float]] = ((-1.0, 2.0), (-1.5, 1.5)),
  ) -> None:
    self.robot_version: RobotVersion = robot_version
    self.robot_xml: Path = get_dragonbot_xml(robot_version)
    self.head_mode: HeadMode = head_mode
    self.allow_base: bool = bool(allow_base)
    self.max_base_lin_vel: float = max(0.0, float(max_base_lin_vel))
    self.max_base_ang_vel: float = max(0.0, float(max_base_ang_vel))
    self._init_base_pose = (
        np.array([float(v) for v in initial_base_pose], dtype=np.float64).reshape(3)
        if initial_base_pose is not None
        else np.zeros(3, dtype=np.float64)
    )
    self.base_arena_xy = (
        (float(base_arena_xy[0][0]), float(base_arena_xy[0][1])),
        (float(base_arena_xy[1][0]), float(base_arena_xy[1][1])),
    )
    self.base_pose_cmd = self._init_base_pose.copy()
    self._base_vel_local_cur = np.zeros(3, dtype=np.float64)
    self._init_head_pt = (
        clamp_head_pan_tilt(initial_head_pan_tilt_rad)
        if initial_head_pan_tilt_rad is not None
        else HEAD_FIXED_DOWN_RAD.copy()
    )
    self.clutter_objects: list[dict[str, Any]] = list(clutter_objects or [])
    self.initial_loc_bias_xy_m = (float(initial_loc_bias_xy_m[0]), float(initial_loc_bias_xy_m[1]))
    self.transparent_depth_dropout_prob = float(np.clip(transparent_depth_dropout_prob, 0.0, 0.98))
    self.mid_approach_shift = dict(mid_approach_shift) if mid_approach_shift is not None else None
    self._mid_shift_applied: bool = False
    self._custom_task_instruction = custom_task_instruction
    self.shelf_pair_mode: bool = bool(shelf_pair_mode)
    self.shelf_asset: str = (
        ("real" if obj_name.startswith("real_") else "synthetic")
        if shelf_asset == "auto"
        else str(shelf_asset)
    )
    self.shelf_tier: int = int(shelf_tier)
    self._rack_pos_arg = rack_pos
    self._partner_xy_arg = partner_xy
    self._partner_yaw_arg = partner_yaw_rad
    self.shelf_meta: Optional[dict[str, Any]] = None
    self.shelf_grader: Any = None

    self.obj_name = obj_name
    self.obj_state = obj_state
    self.regime = HARDWARE_REGIMES[regime] if isinstance(regime, str) else regime
    self.seed = int(seed)
    self.extended_reach = bool(extended_reach)
    self.max_yam_vel = float(max_yam_vel)
    self.sensor_noise = bool(sensor_noise)
    self.record_video_path = Path(record_video_path) if record_video_path is not None else None
    self.video_fps = int(video_fps)
    self.render_w, self.render_h = int(render_res[0]), int(render_res[1])

    self.rng = np.random.default_rng(self.seed)
    # Dedicated RNG streams so extra closed-loop camera renders NEVER perturb motor physics (strict CRN!)
    self._cam_rng = np.random.default_rng(self.seed + 20003)
    self._hand_rng = np.random.default_rng(self.seed + 10007)
    self.obj_spec = get_object_spec(obj_name)

    # Sample or use provided spawn pose inside verified sweet spot
    if spawn_xy is None:
      xr = EXTENDED_X if self.extended_reach else SWEET_SPOT_X
      yr = EXTENDED_Y if self.extended_reach else SWEET_SPOT_Y
      self.spawn_xy = (
          float(self.rng.uniform(xr[0], xr[1])),
          float(self.rng.uniform(yr[0], yr[1])),
      )
    else:
      self.spawn_xy = (float(spawn_xy[0]), float(spawn_xy[1]))

    self.spawn_yaw_rad = (
        float(spawn_yaw_rad)
        if spawn_yaw_rad is not None
        else float(self.rng.uniform(-math.pi, math.pi))
    )
    self.drop_xy = self.spawn_xy

    # Sample domain-randomized floor & object friction
    self.floor_mu = float(self.rng.uniform(0.45, 0.65)) if sensor_noise else 0.55
    self.obj_mu = (
        float(self.rng.uniform(*self.obj_spec.friction_range))
        if sensor_noise
        else float(np.mean(self.obj_spec.friction_range))
    )
    tip_jitter = float(self.rng.uniform(-0.04, 0.04)) if sensor_noise else 0.0

    # Build MjSpec from exact calibrated dragonbot.xml (v02) or dragonbot_v03.xml (v03)
    spec = mujoco.MjSpec.from_file(str(self.robot_xml))
    spec.visual.global_.offwidth = max(1280, self.render_w)
    spec.visual.global_.offheight = max(960, self.render_h)

    # Garage lighting & speckled epoxy floor
    light1 = spec.worldbody.add_light()
    light1.pos = [0.6, 0.2, 2.2]
    light1.dir = [0.0, 0.0, -1.0]
    light1.diffuse = [0.85, 0.85, 0.82]
    light1.specular = [0.25, 0.25, 0.25]

    light2 = spec.worldbody.add_light()
    light2.pos = [1.4, -0.8, 1.5]
    light2.dir = [-0.6, 0.4, -0.7]
    light2.diffuse = [0.45, 0.45, 0.48]

    if EPOXY_TEX_PATH.exists():
      tex = spec.add_texture()
      tex.name = "garage_epoxy_tex"
      tex.type = mujoco.mjtTexture.mjTEXTURE_2D
      tex.file = str(EPOXY_TEX_PATH.resolve())
      mat = spec.add_material()
      mat.name = "garage_epoxy_mat"
      mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "garage_epoxy_tex"
      mat.texrepeat = [4.0, 4.0]
      mat.roughness = 0.65
      mat.rgba = [0.85, 0.86, 0.88, 1.0]
    else:
      mat = spec.add_material()
      mat.name = "garage_epoxy_mat"
      mat.rgba = [0.62, 0.64, 0.67, 1.0]
      mat.roughness = 0.65

    floor = spec.worldbody.add_geom()
    floor.name = "garage_floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [5.0, 5.0, 0.05]
    floor.pos = [0.0, 0.0, 0.0]
    floor.material = "garage_epoxy_mat"
    floor.contype = 1
    floor.conaffinity = 1
    floor.condim = 4
    floor.friction = [self.floor_mu, 0.008, 0.0005]
    floor.solref = [0.008, 1.0]

    # External side camera for rollout diagnostic videos (NEVER exposed in Observation!)
    ext_cam = spec.worldbody.add_camera()
    ext_cam.name = "ext_side_cam"
    if self.shelf_pair_mode and self.allow_base:
      # Wide mobile-manipulation vantage covering floor approach, 90-deg turn, and 4-tier rack
      ext_cam.pos = [1.10, -1.25, 0.92]
      fwd = np.array([-0.68, 1.37, -0.64], dtype=np.float64)
      ext_cam.fovy = 56.0
    elif self.shelf_pair_mode:
      # Wider vantage showing BOTH floor sweet spot and 3-layer wooden shoe rack on left!
      ext_cam.pos = [0.95, -1.05, 0.80]
      fwd = np.array([-0.46, 1.24, -0.56], dtype=np.float64)
      ext_cam.fovy = 52.0
    else:
      ext_cam.pos = [0.65, -0.95, 0.45]
      fwd = np.array([-0.10, 0.95, -0.31], dtype=np.float64)
      ext_cam.fovy = 48.0
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    r_cam = np.column_stack([right, up, -fwd])
    q_cam = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q_cam, r_cam.ravel())
    ext_cam.quat = q_cam.tolist()

    # Add realistic target object
    add_benchmark_object_to_spec(
        spec,
        obj_name=self.obj_name,
        state=self.obj_state,
        xy=self.spawn_xy,
        yaw_rad=self.spawn_yaw_rad,
        friction_slide=self.obj_mu,
    )

    # Optional multi-layer shoe rack + movable matching partner shoe on Layer 2
    if self.shelf_pair_mode:
      if self.shelf_asset == "real":
        from simulation.dragonbot_grasp_bench.real2sim_assets import (
            REAL_RACK_DEFAULT_PARTNER_XY,
            REAL_RACK_DEFAULT_PARTNER_YAW_RAD,
            REAL_RACK_DEFAULT_POS,
            add_real_shoe_shelf_to_spec,
            get_partner_shoe_name,
        )

        rpos = tuple(float(v) for v in self._rack_pos_arg) if self._rack_pos_arg is not None else REAL_RACK_DEFAULT_POS
        pxy = (
            (float(self._partner_xy_arg[0]), float(self._partner_xy_arg[1]))
            if self._partner_xy_arg is not None
            else (
                REAL_RACK_DEFAULT_PARTNER_XY[0] + (float(self.rng.uniform(-0.015, 0.015)) if self.sensor_noise else 0.0),
                REAL_RACK_DEFAULT_PARTNER_XY[1] + (float(self.rng.uniform(-0.008, 0.008)) if self.sensor_noise else 0.0),
            )
        )
        pyaw = (
            float(self._partner_yaw_arg)
            if self._partner_yaw_arg is not None
            else REAL_RACK_DEFAULT_PARTNER_YAW_RAD + (float(self.rng.uniform(-0.08, 0.08)) if self.sensor_noise else 0.0)
        )
        self.shelf_meta = add_real_shoe_shelf_to_spec(
            spec,
            partner_shoe_name=get_partner_shoe_name(self.obj_name),
            partner_xy=pxy,
            partner_yaw_rad=pyaw,
            rack_pos=rpos,
            target_tier=self.shelf_tier,
        )
      else:
        from simulation.dragonbot_grasp_bench.shelf_assets import (
            DEFAULT_PARTNER_XY,
            DEFAULT_PARTNER_YAW_RAD,
            add_multi_layer_shoe_shelf_to_spec,
        )

        pxy = (
            (float(self._partner_xy_arg[0]), float(self._partner_xy_arg[1]))
            if self._partner_xy_arg is not None
            else (
                DEFAULT_PARTNER_XY[0] + (float(self.rng.uniform(-0.015, 0.015)) if self.sensor_noise else 0.0),
                DEFAULT_PARTNER_XY[1] + (float(self.rng.uniform(-0.012, 0.012)) if self.sensor_noise else 0.0),
            )
        )
        pyaw = (
            float(self._partner_yaw_arg)
            if self._partner_yaw_arg is not None
            else DEFAULT_PARTNER_YAW_RAD + (float(self.rng.uniform(-0.10, 0.10)) if self.sensor_noise else 0.0)
        )
        self.shelf_meta = add_multi_layer_shoe_shelf_to_spec(
            spec,
            partner_shoe_name=self.obj_name,
            partner_xy=pxy,
            partner_yaw_rad=pyaw,
        )

    # Optional distractor clutter objects (adversarial multi-object scenes)
    for idx_c, c_cfg in enumerate(self.clutter_objects):
      c_name = str(c_cfg["obj_name"])
      c_state = c_cfg.get("obj_state", "upright")
      c_xy = (float(c_cfg["xy"][0]), float(c_cfg["xy"][1]))
      c_yaw = float(c_cfg.get("yaw_rad", 0.0))
      c_spec = get_object_spec(c_name)
      c_mu = float(np.mean(c_spec.friction_range))
      add_benchmark_object_to_spec(
          spec,
          obj_name=c_name,
          state=c_state,
          xy=c_xy,
          yaw_rad=c_yaw,
          friction_slide=c_mu,
          body_name=f"distractor_{idx_c}",
          name_prefix=f"dist{idx_c}_",
      )

    self.model = spec.compile()
    self.data = mujoco.MjData(self.model)
    self._fk_data = mujoco.MjData(self.model)

    # Resolve actuator & head joint indices dynamically (handles both V0.2 nu=16 and V0.3 nu=18!)
    self._hand_act_ids = find_hand_actuator_ids(self.model)
    self._head_act_ids = find_head_actuator_ids(self.model)
    self._head_qpos_ids = find_head_qpos_ids(self.model)
    self._grasp_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")

    # Apply calibrated Aero Hand friction, condim=4, solref, and force limits
    configure_hand_contacts(self.model, self.regime, friction_jitter=tip_jitter)

    # Guard & hand current model
    self.guard = DragonbotCollisionGuard(
        xml_path=self.robot_xml,
        self_margin_m=self_margin_m,
        floor_clearance_m=floor_clearance_m,
    )
    self.empty_model = load_empty_current_model()
    self.hand_sim = AeroHandSimModel(
        self.regime,
        empty_model=self.empty_model,
        rng=self._hand_rng,
        hand_act_ids=self._hand_act_ids,
    )

    # Episode-level small camera extrinsic jitter (+-3 mm) for sim-to-real robustness
    self._cam_pos_jitter: dict[str, np.ndarray] = {
        c: (self.rng.uniform(-0.003, 0.003, size=3) if self.sensor_noise else np.zeros(3))
        for c in ("head_cam", "wrist_cam", "base_cam")
    }

    # Lazy offscreen renderers (created on first camera read)
    self._rgb_renderer: Optional[mujoco.Renderer] = None
    self._depth_renderer: Optional[mujoco.Renderer] = None
    self._vid_renderer: Optional[mujoco.Renderer] = None
    self._video_frames: list[np.ndarray] = []
    self._next_video_t: float = 0.0

    self.q_cmd = ARM_POSES["unfold"].copy()
    self.head_pt_cmd: Optional[np.ndarray] = (
        self._init_head_pt.copy() if self._head_act_ids is not None else None
    )
    self.hand_sliders_cmd = HAND_OPEN_SLIDERS.copy()
    self.hand_torque_limit_cmd: Optional[np.ndarray] = None
    self._task_instruction = self._custom_task_instruction or self.obj_spec.instruction
    self.grader: Optional[EpisodeGrader] = None

  def _ensure_renderers(self) -> None:
    if self._rgb_renderer is None:
      self._rgb_renderer = mujoco.Renderer(self.model, height=self.render_h, width=self.render_w)
    if self._depth_renderer is None:
      self._depth_renderer = mujoco.Renderer(self.model, height=self.render_h, width=self.render_w)
      self._depth_renderer.enable_depth_rendering()

  def _render_camera(self, cam_name: str) -> CameraFrame:
    self._ensure_renderers()
    assert self._rgb_renderer is not None and self._depth_renderer is not None

    # Hide collision group 3 and site group 4 in camera observations (realistic visual appearance)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1
    opt.geomgroup[1] = 1
    opt.geomgroup[2] = 1
    opt.sitegroup[:] = 0

    self._rgb_renderer.update_scene(self.data, camera=cam_name, scene_option=opt)
    rgb = self._rgb_renderer.render().copy()

    depth_m: Optional[np.ndarray] = None
    if cam_name != "base_cam":
      self._depth_renderer.update_scene(self.data, camera=cam_name, scene_option=opt)
      raw_depth = self._depth_renderer.render().astype(np.float32)
      # Mask out background / beyond RealSense range
      valid = np.isfinite(raw_depth) & (raw_depth > 0.08) & (raw_depth < 4.5)
      d = np.where(valid, raw_depth, 0.0).astype(np.float32)

      if self.sensor_noise:
        if cam_name == "wrist_cam":
          # RealSense D435 calibrated noise: sigma_z ~ 2.5 mm + 4% edge/specular dropout
          noise = self._cam_rng.normal(0.0, 0.0025, size=d.shape).astype(np.float32)
          drop = self._cam_rng.random(d.shape) < 0.04
          d = np.where((d > 0.0) & (~drop), np.maximum(0.08, d + noise), 0.0)
        elif cam_name == "head_cam":
          # RealSense D455 calibrated noise: sigma_z ~ 4.5 mm + 12% dropout
          noise = self._cam_rng.normal(0.0, 0.0045, size=d.shape).astype(np.float32)
          drop = self._cam_rng.random(d.shape) < 0.12
          d = np.where((d > 0.0) & (~drop), np.maximum(0.15, d + noise), 0.0)
      depth_m = d.astype(np.float32)

    cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
    fovy = float(self.model.cam_fovy[cam_id])
    K = _cam_K_for_mj_fovy(fovy, self.render_w, self.render_h)
    cur_head_pt = self._get_head_pan_tilt()
    T_base_cam = camera_pose_opencv_in_base(
        self.model, self.data.qpos[3:9], cam_name, data=self._fk_data, head_pan_tilt_rad=cur_head_pt
    )
    T_base_cam[:3, 3] += self._cam_pos_jitter.get(cam_name, np.zeros(3))

    # Optional adversarial initial localization / far-scan calibration bias (+-15..25 mm):
    # Applies to head_cam and far-scan wrist_cam (wrist_z > 0.34 m); close-up eye-in-hand
    # pre-grasp view (wrist_z <= 0.34 m) observes object & fingertips in the same optical frame!
    bx, by = self.initial_loc_bias_xy_m
    if abs(bx) > 1e-6 or abs(by) > 1e-6:
      wrist_z = float(self.data.site_xpos[self._grasp_site_id, 2]) if self._grasp_site_id >= 0 else 0.5
      if cam_name == "head_cam" or (cam_name == "wrist_cam" and wrist_z > 0.34):
        T_base_cam[0, 3] += bx
        T_base_cam[1, 3] += by

    # Optional adversarial transparent-PET depth dropout (70-90% depth missing on foreground object)
    if depth_m is not None and self.transparent_depth_dropout_prob > 0.0:
      # Identify pixels whose 3D back-projection sits above the floor inside the workspace ROI
      h_d, w_d = depth_m.shape
      valid_d = depth_m > 0.0
      if np.any(valid_d):
        uu, vv = np.meshgrid(np.arange(w_d, dtype=np.float32), np.arange(h_d, dtype=np.float32))
        z_c = depth_m[valid_d]
        x_c = (uu[valid_d] - float(K[0, 2])) * z_c / float(K[0, 0])
        y_c = (vv[valid_d] - float(K[1, 2])) * z_c / float(K[1, 1])
        R = T_base_cam[:3, :3].astype(np.float32)
        t = T_base_cam[:3, 3].astype(np.float32)
        xw = R[0, 0] * x_c + R[0, 1] * y_c + R[0, 2] * z_c + t[0]
        yw = R[1, 0] * x_c + R[1, 1] * y_c + R[1, 2] * z_c + t[1]
        zw = R[2, 0] * x_c + R[2, 1] * y_c + R[2, 2] * z_c + t[2]
        on_obj = (zw > 0.012) & (zw < 0.25) & (xw > 0.40) & (xw < 0.88) & (np.abs(yw) < 0.28)
        if np.any(on_obj):
          drop_obj = on_obj & (self._cam_rng.random(on_obj.shape) < self.transparent_depth_dropout_prob)
          z_new = np.where(drop_obj, 0.0, z_c).astype(np.float32)
          depth_m = depth_m.copy()
          depth_m[valid_d] = z_new

    return CameraFrame(
        rgb=rgb,
        depth_m=depth_m,
        K=K,
        T_base_cam=T_base_cam,
        timestamp_s=float(self.data.time),
    )

  def _get_head_pan_tilt(self) -> Optional[np.ndarray]:
    if self._head_qpos_ids is None:
      return None
    return np.array(
        [float(self.data.qpos[self._head_qpos_ids[0]]), float(self.data.qpos[self._head_qpos_ids[1]])],
        dtype=np.float64,
    )

  def _capture_video_frame(self, label: str = "") -> None:
    if self.record_video_path is None:
      return
    if self.data.time < self._next_video_t:
      return
    self._next_video_t = float(self.data.time) + 1.0 / max(self.video_fps, 1)

    vw, vh = 320, 240
    if self._vid_renderer is None:
      self._vid_renderer = mujoco.Renderer(self.model, height=vh, width=vw)

    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1
    opt.geomgroup[1] = 1
    opt.geomgroup[2] = 1
    opt.sitegroup[:] = 0

    tiles = []
    for cname, title in (
        ("ext_side_cam", "Side External"),
        ("head_cam", "head_cam (D455)"),
        ("wrist_cam", "wrist_cam (D435)"),
        ("base_cam", "base_cam (C930e)"),
    ):
      self._vid_renderer.update_scene(self.data, camera=cname, scene_option=opt)
      im = Image.fromarray(self._vid_renderer.render().copy())
      dr = ImageDraw.Draw(im)
      dr.rectangle([0, 0, vw, 20], fill=(15, 18, 24))
      dr.text((6, 4), title, fill=(230, 240, 255))
      tiles.append(np.asarray(im, dtype=np.uint8))

    grid = np.vstack([np.hstack([tiles[0], tiles[1]]), np.hstack([tiles[2], tiles[3]])])
    # Add bottom telemetry bar (44 px)
    bar = Image.new("RGB", (vw * 2, 46), (16, 18, 24))
    dr = ImageDraw.Draw(bar)
    ma = np.abs(self.hand_sim.last_currents_ma)
    z_low = self.grader.max_lowest_z_m if self.grader else 0.0
    hold_s = self.grader.max_continuous_hold_s if self.grader else 0.0
    line1 = (
        f"t={self.data.time:5.2f}s | {self.obj_name} ({self.obj_state}) | {self.regime.name} | "
        f"maxZ={z_low*100:4.1f}cm hold={hold_s:3.1f}s | latch={'YES!' if self.hand_sim.latched else 'no'}"
    )
    base_tag = (
        f" | base=({self.data.qpos[0]:+.2f},{self.data.qpos[1]:+.2f},{math.degrees(self.data.qpos[2]):+.0f}d)"
        if self.allow_base
        else ""
    )
    line2 = (
        f"mA: th_a={ma[0]:4.0f} th_f={ma[2]:4.0f} idx={ma[3]:4.0f} mid={ma[4]:4.0f} "
        f"rng={ma[5]:4.0f} pnk={ma[6]:4.0f} (cap={self.regime.i_latch_ma:.0f}){base_tag} {label}"
    )
    dr.text((8, 6), line1, fill=(130, 245, 165) if not self.hand_sim.latched else (255, 95, 95))
    dr.text((8, 25), line2, fill=(220, 225, 235))
    frame = np.vstack([grid, np.asarray(bar, dtype=np.uint8)])
    self._video_frames.append(frame)

  def save_video(self, out_path: Optional[Path] = None) -> Optional[Path]:
    path = out_path or self.record_video_path
    if path is None or not self._video_frames:
      return None
    path.parent.mkdir(parents=True, exist_ok=True)
    h, w, _ = self._video_frames[0].shape
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{w}x{h}", "-pix_fmt", "rgb24",
        "-r", str(self.video_fps),
        "-i", "-",
        "-an", "-vcodec", "libx264", "-pix_fmt", "yuv420p",
        "-crf", "24", "-preset", "fast",
        str(path),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None
    for fr in self._video_frames:
      proc.stdin.write(fr.tobytes())
    proc.stdin.close()
    proc.wait(timeout=30)
    return path if proc.returncode == 0 else None

  def _physics_step_n(self, n_substeps: int) -> None:
    dt_sub = float(self.model.opt.timestep)
    for _ in range(n_substeps):
      # Apply hand open immediately if latched
      if self.hand_sim.latched:
        self.hand_sliders_cmd = HAND_OPEN_SLIDERS.copy()
      act_deg = self.hand_sim.read_actuations_deg(self.data)
      self.hand_sim.apply_torque_limits(self.model, act_deg, self.hand_torque_limit_cmd)

      self.data.ctrl[0:3] = self.base_pose_cmd
      self.data.ctrl[3:9] = self.q_cmd
      if self._head_act_ids is not None and self.head_pt_cmd is not None:
        self.data.ctrl[self._head_act_ids[0]] = float(self.head_pt_cmd[0])
        self.data.ctrl[self._head_act_ids[1]] = float(self.head_pt_cmd[1])
      self.data.ctrl[self._hand_act_ids] = sliders_to_mj_hand_ctrl(self.hand_sliders_cmd)

      # Real YAM arm (DM4340/DM4310) runs gravity-compensated MIT PD (< 2 mm droop).
      # Split step1 -> apply gravity bias feedforward on YAM joints [3:9] -> step2.
      mujoco.mj_step1(self.model, self.data)
      self.data.qfrc_applied[:] = 0.0
      self.data.qfrc_applied[3:9] = self.data.qfrc_bias[3:9]
      mujoco.mj_step2(self.model, self.data)
      self.hand_sim.update_after_step(self.data, dt_sub)

  def reset(self, *, task_instruction: str = "", policy_name: str = "policy") -> Observation:
    default_shelf_instr = (
        f"Pick up the {self.obj_name} on the floor and arrange it neatly on the multi-layer shelf "
        "aligned next to its partner shoe."
    )
    self._task_instruction = (
        task_instruction
        or self._custom_task_instruction
        or (default_shelf_instr if self.shelf_pair_mode else self.obj_spec.instruction)
    )
    mujoco.mj_resetData(self.model, self.data)
    self.hand_sim.reset()
    self._video_frames.clear()
    self._next_video_t = 0.0
    self._mid_shift_applied = False

    # Start safely unfolded (equivalent to home -> unfold transit at reset)
    self.q_cmd = ARM_POSES["unfold"].copy()
    self.hand_sliders_cmd = HAND_OPEN_SLIDERS.copy()
    self.hand_torque_limit_cmd = None
    self.base_pose_cmd = self._init_base_pose.copy()
    self._base_vel_local_cur[:] = 0.0
    self.data.qpos[0:3] = self.base_pose_cmd
    self.data.qpos[3:9] = self.q_cmd
    self.data.ctrl[0:3] = self.base_pose_cmd
    self.data.ctrl[3:9] = self.q_cmd
    if self._head_qpos_ids is not None and self._head_act_ids is not None:
      self.head_pt_cmd = self._init_head_pt.copy()
      self.data.qpos[self._head_qpos_ids[0]] = float(self.head_pt_cmd[0])
      self.data.qpos[self._head_qpos_ids[1]] = float(self.head_pt_cmd[1])
      self.data.ctrl[self._head_act_ids[0]] = float(self.head_pt_cmd[0])
      self.data.ctrl[self._head_act_ids[1]] = float(self.head_pt_cmd[1])
    self.data.ctrl[self._hand_act_ids] = sliders_to_mj_hand_ctrl(self.hand_sliders_cmd)
    mujoco.mj_forward(self.model, self.data)

    # Settle target object onto floor until true static rest (handles rocking thin-edge spawns like flat sandals)
    self._physics_step_n(400)
    obj_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "target_object")
    quiet_streak = 0
    for _ in range(32):
      v_obj = float(np.linalg.norm(self.data.cvel[obj_bid])) if obj_bid >= 0 else 0.0
      if v_obj < 0.008:
        quiet_streak += 1
        if quiet_streak >= 3:
          break
      else:
        quiet_streak = 0
      self._physics_step_n(50)
    # Anchor return-to-origin drop_xy to the actual resting CoM XY (`xipos`, matching EpisodeGrader._obj_center!)
    if obj_bid >= 0:
      self.drop_xy = (float(self.data.xipos[obj_bid, 0]), float(self.data.xipos[obj_bid, 1]))
    self.data.time = 0.0
    self.hand_sim.reset()

    # Initialize grader on settled object
    self.grader = EpisodeGrader(
        model=self.model,
        data=self.data,
        obj_name=self.obj_name,
        obj_state=self.obj_state,
        regime_name=self.regime.name,
        i_latch_ma=self.regime.i_latch_ma,
        seed=self.seed,
        policy_name=policy_name,
        spawn_xy=self.spawn_xy,
        spawn_yaw_rad=self.spawn_yaw_rad,
        drop_xy=self.drop_xy,
    )
    if self.shelf_pair_mode:
      from simulation.dragonbot_grasp_bench.shelf_assets import SHELF_TIER2_Z, ShelfPairGrader

      tgt_sz = float(
          (self.shelf_meta or {}).get("target_shelf_z", (self.shelf_meta or {}).get("shelf_tier2_z", SHELF_TIER2_Z))
      )
      self.shelf_grader = ShelfPairGrader(
          model=self.model,
          data=self.data,
          obj_name=self.obj_name,
          obj_state=self.obj_state,
          regime_name=self.regime.name,
          seed=self.seed,
          policy_name=policy_name,
          head_mode=self.head_mode,
          target_shelf_z=tgt_sz,
          target_tier=self.shelf_tier,
      )
    else:
      self.shelf_grader = None
    self._capture_video_frame("reset")
    return self.get_observation()

  def step(self, action: Action, duration_s: float = 0.05) -> tuple[Observation, StepInfo]:
    dur = max(float(self.model.opt.timestep), float(duration_s))
    info = StepInfo()

    if action.base_vel_local is not None:
      if not self.allow_base:
        info.safety_event = "base_vel_local ignored (stationary sweet-spot mode)"
      else:
        v_req = np.asarray(action.base_vel_local, dtype=np.float64).reshape(3).copy()
        lin_norm = math.hypot(float(v_req[0]), float(v_req[1]))
        if lin_norm > self.max_base_lin_vel and self.max_base_lin_vel > 0.0:
          scale = self.max_base_lin_vel / lin_norm
          v_req[0] *= scale
          v_req[1] *= scale
        elif self.max_base_lin_vel <= 0.0:
          v_req[0] = 0.0
          v_req[1] = 0.0
        v_req[2] = float(np.clip(v_req[2], -self.max_base_ang_vel, self.max_base_ang_vel))

        # Smooth acceleration ramp (faster decel to 0 so stopping before grasp is crisp)
        stopping = (lin_norm < 1e-6 and abs(float(v_req[2])) < 1e-6)
        a_lin = 1.2 if stopping else 0.6
        a_ang = 3.6 if stopping else 1.8
        max_dv = np.array([a_lin * dur, a_lin * dur, a_ang * dur], dtype=np.float64)
        v_cmd = self._base_vel_local_cur + np.clip(v_req - self._base_vel_local_cur, -max_dv, max_dv)
        self._base_vel_local_cur = v_cmd

        yaw = float(self.data.qpos[2])
        cy, sy = math.cos(yaw), math.sin(yaw)
        wx = cy * float(v_cmd[0]) - sy * float(v_cmd[1])
        wy = sy * float(v_cmd[0]) + cy * float(v_cmd[1])
        # Integrate joint_th continuously (NEVER wrap across +-pi to avoid 2*pi position-actuator whip-spin!)
        cand = self.base_pose_cmd + np.array([wx * dur, wy * dur, float(v_cmd[2]) * dur], dtype=np.float64)
        cand[0] = float(np.clip(cand[0], self.base_arena_xy[0][0], self.base_arena_xy[0][1]))
        cand[1] = float(np.clip(cand[1], self.base_arena_xy[1][0], self.base_arena_xy[1][1]))
        self.base_pose_cmd = cand
    elif self.allow_base:
      self._base_vel_local_cur[:] = 0.0

    # 1. Hand command (clamped strictly; ignored if bridge latched open)
    if not self.hand_sim.latched:
      if action.hand_q16 is not None:
        self.hand_sliders_cmd = hand_q16_to_sliders(action.hand_q16)
      elif action.hand_sliders is not None:
        self.hand_sliders_cmd = clamp_hand_sliders(action.hand_sliders)
      if action.hand_torque_limit_ma is not None:
        self.hand_torque_limit_cmd = np.asarray(action.hand_torque_limit_ma, dtype=np.float64).reshape(7)
    else:
      self.hand_sliders_cmd = HAND_OPEN_SLIDERS.copy()

    # 1b. V0.3 Head Pan-Tilt command (rate-limited in active mode; locked in fixed_down mode)
    if self._head_act_ids is not None and self.head_pt_cmd is not None:
      if self.head_mode == "fixed_down":
        self.head_pt_cmd = self._init_head_pt.copy()
      elif action.head_pan_tilt_target is not None:
        pt_tgt = clamp_head_pan_tilt(action.head_pan_tilt_target)
        max_h_step = HEAD_MAX_VEL_RAD_S * dur
        dh = pt_tgt - self.head_pt_cmd
        max_dh = float(np.max(np.abs(dh)))
        self.head_pt_cmd = (
            self.head_pt_cmd + dh * (max_h_step / max_dh) if max_dh > max_h_step else pt_tgt.copy()
        )

    # 2. YAM arm command (rate-limited + CollisionGuard-checked)
    q_start = self.q_cmd.copy()
    cur_head_pt = self._get_head_pan_tilt()
    if action.yam_q_target is not None:
      q_tgt = np.asarray(action.yam_q_target, dtype=np.float64).reshape(6)
      max_step = self.max_yam_vel * dur
      delta = q_tgt - q_start
      max_d = float(np.max(np.abs(delta)))
      q_next = q_start + delta * (max_step / max_d) if max_d > max_step else q_tgt.copy()

      chk = self.guard.check_path(
          q_start, q_next, q_hand=self.data.qpos[9:25], head_pan_tilt=cur_head_pt
      )
      info.min_clearance_m = chk.min_clearance_m
      if not chk.safe:
        info.collision_blocked = True
        info.safety_event = chk.violation
      else:
        self.q_cmd = q_next.copy()
    else:
      chk = self.guard.check_pose(
          self.q_cmd, q_hand=self.data.qpos[9:25], head_pan_tilt=cur_head_pt
      )
      info.min_clearance_m = chk.min_clearance_m

    # 2b. Optional adversarial mid-approach object shift/rotation (simulates bumped/shifted target)
    if (
        self.mid_approach_shift is not None
        and not self._mid_shift_applied
        and float(self.data.time) >= float(self.mid_approach_shift.get("trigger_t", 4.5))
    ):
      fj_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "target_object_freejoint")
      obj_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "target_object")
      if fj_id >= 0 and obj_bid >= 0:
        qadr = int(self.model.jnt_qposadr[fj_id])
        dadr = int(self.model.jnt_dofadr[fj_id])
        dxy = self.mid_approach_shift.get("dxy", [0.025, -0.015])
        dyaw = math.radians(float(self.mid_approach_shift.get("dyaw_deg", 15.0)))
        self.data.qpos[qadr + 0] += float(dxy[0])
        self.data.qpos[qadr + 1] += float(dxy[1])
        # Apply world-Z yaw delta to quaternion [w, x, y, z]
        qz = np.array([math.cos(0.5 * dyaw), 0.0, 0.0, math.sin(0.5 * dyaw)], dtype=np.float64)
        q_cur_obj = self.data.qpos[qadr + 3 : qadr + 7].copy()
        q_new = np.zeros(4, dtype=np.float64)
        mujoco.mju_mulQuat(q_new, qz, q_cur_obj)
        self.data.qpos[qadr + 3 : qadr + 7] = q_new
        self.data.qvel[dadr : dadr + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self._mid_shift_applied = True
        # Update grader's reference resting pose so G2 doesn't blame robot for external shift
        # and G4 grades placement relative to the shifted resting pose
        if self.grader is not None:
          self.grader.init_pos = self.grader._obj_center(self.data)
          self.grader.init_quat = self.data.xquat[obj_bid].copy()
          self.drop_xy = (float(self.data.xipos[obj_bid, 0]), float(self.data.xipos[obj_bid, 1]))
          self.grader.drop_xy = np.asarray(self.drop_xy, dtype=np.float64)

    # 3. Advance MuJoCo physics
    n_sub = max(1, int(round(dur / float(self.model.opt.timestep))))
    self._physics_step_n(n_sub)

    info.hand_net_contact_ma = self.hand_sim.last_net_contact_ma.copy()
    if self.hand_sim.latched and info.safety_event is None:
      info.safety_event = f"hand_latched:{self.hand_sim.latch_reason}"

    # 4. Update automated G1-G5 grader
    if self.grader is not None:
      self.grader.update(
          data=self.data,
          dt_s=n_sub * float(self.model.opt.timestep),
          collision_blocked=info.collision_blocked,
          min_clearance_m=info.min_clearance_m,
          hand_sliders_cmd=self.hand_sliders_cmd,
          hand_latched=self.hand_sim.latched,
          latch_reason=self.hand_sim.latch_reason,
          peak_total_ma=self.hand_sim.peak_total_ma,
          peak_sustained_ma=self.hand_sim.peak_sustained_ma,
          peak_net_ma=self.hand_sim.peak_net_ma,
          max_temp_c=float(np.max(self.hand_sim.temps_c)),
      )

    if self.shelf_grader is not None:
      self.shelf_grader.update(
          data=self.data,
          dt_s=n_sub * float(self.model.opt.timestep),
          collision_blocked=info.collision_blocked,
          min_clearance_m=info.min_clearance_m,
          hand_sliders_cmd=self.hand_sliders_cmd,
          hand_latched=self.hand_sim.latched,
          latch_reason=self.hand_sim.latch_reason,
          peak_sustained_ma=self.hand_sim.peak_sustained_ma,
          max_temp_c=float(np.max(self.hand_sim.temps_c)),
      )

    self._capture_video_frame()
    obs = self.get_observation(cameras=action.request_cameras)
    return obs, info

  def get_observation(self, cameras: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam")) -> Observation:
    cam_dict: dict[str, CameraFrame] = {}
    for cname in cameras:
      cam_dict[cname] = self._render_camera(cname)
    return Observation(
        timestamp_s=float(self.data.time),
        yam_q=self.data.qpos[3:9].copy(),
        yam_dq=self.data.qvel[3:9].copy(),
        hand_actuations_deg=self.hand_sim.last_actuations_deg.copy(),
        hand_currents_ma=self.hand_sim.last_currents_ma.copy(),
        hand_temps_c=self.hand_sim.temps_c.copy(),
        hand_latched=self.hand_sim.latched,
        cameras=cam_dict,
        base_pose_world=(self.data.qpos[0:3].copy() if self.allow_base else None),
        task_instruction=self._task_instruction,
        head_pan_tilt_rad=self._get_head_pan_tilt(),
    )

  def grade(self, policy_status: str = "succeeded") -> GradeReport:
    assert self.grader is not None, "Call reset() before grade()"
    return self.grader.finalize(self.data, policy_status=policy_status)

  def grade_shelf_pair(self, policy_status: str = "succeeded") -> Any:
    assert self.shelf_grader is not None, "grade_shelf_pair requires shelf_pair_mode=True"
    return self.shelf_grader.finalize(self.data, policy_status=policy_status)

  def safe_park(self) -> None:
    """Opens hand and smoothly transits via `unfold` -> `home [0..0]`."""
    self._base_vel_local_cur[:] = 0.0
    if self.allow_base:
      self.base_pose_cmd = self.data.qpos[0:3].copy()
    self.hand_sliders_cmd = HAND_OPEN_SLIDERS.copy()
    self._physics_step_n(150)
    for wp in plan_unfold_waypoints(self.q_cmd, ARM_POSES["home"]):
      while float(np.max(np.abs(wp - self.q_cmd))) > 0.01:
        self.step(Action(yam_q_target=wp, hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), duration_s=0.10)

  def close(self) -> None:
    if self._rgb_renderer is not None:
      self._rgb_renderer.close()
      self._rgb_renderer = None
    if self._depth_renderer is not None:
      self._depth_renderer.close()
      self._depth_renderer = None
    if self._vid_renderer is not None:
      self._vid_renderer.close()
      self._vid_renderer = None
