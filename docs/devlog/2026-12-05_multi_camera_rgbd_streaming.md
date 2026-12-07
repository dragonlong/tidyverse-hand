# Multi-Camera Registration & Live RGB-D Streaming (Robot PC -> MacBook)

**Date:** `2026-12-05`  
**Host:** `dragonx@dragonx-MINI-S.local` (Ubuntu + Intel N100) ↔ MacBook (SSH tunnel `127.0.0.1:18775`)

## Summary
Probed, visually verified, and registered all 3 physical cameras mounted on DragonBot V0.2 into [`config/cameras.yaml`](../../config/cameras.yaml) (and companion [`config/cameras.json`](../../config/cameras.json)), and built an end-to-end Robot-PC streaming server + MacBook Python RGB-D observation client and live browser dashboard.

## Registered Cameras (Verified via Live Snapshots)
| Name | Role | Hardware | Serial / Device | USB Link | Parent Body | Resolution & Intrinsics |
|---|---|---|---|---|---|---|
| `head_cam` | `global_head` | Intel RealSense D455 (FW `5.17.0.10`) | `318122301218` | **USB 2.1** (`Bus 003` — move to USB 3.x for HD) | `base_link` | `640×480@15fps` default (`30fps` capable), lazy color-aligned RGB-D (`depth_scale=0.001`, `fx=384.41`, `fy=383.82`, `fovy=64.0°`, EEPROM verified, `visual_preset=1`, `laser_power=300`) |
| `wrist_cam` | `wrist_eye_in_hand` | Intel RealSense D435 (FW `5.17.0.10`) | `332322072836` | **USB 3.2** (`Bus 002`) | `link_6` | `640×480@15fps` default (`30fps` capable), lazy color-aligned RGB-D (`depth_scale=0.001`, `fx=609.41`, `fy=609.61`, `fovy=42.9°`, EEPROM verified); mounted inverted+rolled ~155° under Aero Hand palm (kept unrotated in raw frames) |
| `base_cam` | `mobile_base_front` | Logitech Webcam C930e | `881237AE` (`/dev/v4l/by-id/usb-046d_Logitech_Webcam_C930e_881237AE-video-index0`) | USB 2.0 (`Bus 003`) | `base_link` | `640×480@15fps` RGB-only MJPG (`AUTOFOCUS=0`, `focus=0`; nominal prior intrinsics until ChArUco calibration) |

## Files Added & Updated
- [`config/cameras.yaml`](../../config/cameras.yaml) & [`config/cameras.json`](../../config/cameras.json) — Single source of truth for serial-locked camera registration, stream settings (`15 fps` default, `visual_preset`, `laser_power`), and intrinsics (compatible with `calibrate_hand_eye.py`).
- [`scripts/hardware/camera_stream_server.py`](../../scripts/hardware/camera_stream_server.py) & [`scripts/hardware/05_cameras.sh`](../../scripts/hardware/05_cameras.sh) — Multi-threaded Robot-PC server (`127.0.0.1:18775`) with lazy on-demand `rs.align`, live dark-mode MJPEG dashboard (`/`), lossless PNG RGB (`rgb_format=png`), exact 16-bit (`depth_mode=exact16`) & fast disparity 8-bit (`depth_mode=inv8`) depth, and dynamic `?scale=` with auto-scaled intrinsics.
- [`scripts/hardware/camera_client.py`](../../scripts/hardware/camera_client.py) — MacBook `DragonbotCameraClient` library (`fetch_frame`, `fetch_all`, background streaming `get_obs`, `deproject_pixel`, `to_pointcloud`) + CLI (`--list`, `--view`, `--snapshot`, `--bench`, `--rgb-format`, `--depth-mode`, `--no-depth`).
- [`scripts/hardware/start_cameras_mac.sh`](../../scripts/hardware/start_cameras_mac.sh) — One-click MacBook `--check` / start / `--restart` / `--stop` launcher managing Robot-PC tmux `dragonbot_cams` + SSH tunnel (`aes128-gcm@openssh.com`, `IPQoS=none`).
- [`scripts/calibration/calibrate_hand_eye.py`](../../scripts/calibration/calibrate_hand_eye.py) — Added `--source server` (`--camera-port 18775`) to `intrinsics` and `capture`: streams fast JPEG preview and captures full `640×480` lossless PNG (+ exact 1 mm depth) on `[SPACE]` directly from MacBook.

## Verification Results
- **Robot-PC Idle CPU (Intel N100, 4 cores):** Lazy on-demand `rs.align` + `15 fps` default cut idle camera server CPU **4.3×** from `38.2%` → **`8.8%`** (`2.2%` of total 4-core CPU), leaving full headroom for `yam_safe_controller` (50 Hz), `base_controller` (250 Hz), and `aero_hand_node` (20 Hz). *(Also observed `gdm3` crash-looping headless at `49%` CPU + `6.4 GB` RAM.)*
- **MacBook Streaming over 2.4 GHz Garage WiFi (`~0.8 MB/s`):**
  - **Calibration (`640×480`, `rgb_format=png`, `depth_mode=exact16`):** `589 KB` lossless PNG + exact 1 mm depth in `850 ms`; wired directly into `scripts/calibration/calibrate_hand_eye.py --source server`.
  - **3-Cam Fast RGB-D (`scale=0.5`, `depth_mode=inv8`, `q=75`):** **`11.0 / 11.0 / 11.5 fps`** simultaneously across all 3 cameras (`0.78 MB/s`), matching exact 16-bit depth to **`3.0 mm` at `1.92 m`** (`85.7 KB` at `640×480`).
  - **3-Cam VLA RGB-Only (`scale=0.5`, `--no-depth`, `q=75`):** **`14.2 / 14.0 / 14.0 fps`** simultaneously (`0.63 MB/s`).
- **Browser Dashboard:** `http://127.0.0.1:18775/` verified live with resolution/FPS selectors and display-only 180° flip toggle for `wrist_cam`.

## Next-Session Handoff (Task 3: Camera Calibration)
1. Ensure both tunnels are up on MacBook: `bash scripts/hardware/start_cameras_mac.sh` (`:18775`) and `bash scripts/hardware/start_dragonbot_mac.sh` (`:18765`, for YAM telemetry).
2. Run ChArUco intrinsics for `base_cam` (`head_cam` & `wrist_cam` already have EEPROM intrinsics in `config/cameras.yaml`):
   ```bash
   /opt/homebrew/bin/python3.12 scripts/calibration/calibrate_hand_eye.py intrinsics --cam base_cam --source server --board board_A
   ```
3. Run hand-eye capture & solve for `wrist_cam` (`eye_in_hand`, Board A stationary) and `head_cam` (`eye_to_hand`, Board B on wrist), then floor-bridge `base_cam` and run `verify-overlay` in Studio venv.
4. **Optional Robot-PC hygiene:** Move `head_cam` (D455) to a USB 3.x port/cable for HD support, switch `dragonx-MINI-S` WiFi from 2.4 GHz to 5 GHz (10–30× throughput), and disable headless `gdm3` (`sudo systemctl set-default multi-user.target`) to reclaim ~50% of a core and 6.4 GB RAM.
