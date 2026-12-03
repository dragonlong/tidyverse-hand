# Dragonbot Hardware Bring-Up, Code Sync & Safe Calibration Runbook

Architecture: **MacBook = Primary Control Brain & MuJoCo Studio Digital Twin** (heavy IK, 3D self-collision guard, UI), **Robot PC = Lightweight Hardware Drivers Only** (`yam_safe_controller`, `aero_hand_node`, base `/spacemouse/cmd_vel` driver, and `dragonbot_mac_bridge` over an SSH tunnel).

---

## 1. Code Update & Sync Order (MacBook → GitHub → Robot PC)

Always edit, simulate, and test on the **MacBook** first:

```bash
# 1) On MacBook: verify self-collision guard & digital twin tests before pushing
<studio-venv>/bin/python simulation/dragonbot_digital_twin/test_digital_twin.py

# 2) On MacBook: commit and push to GitHub
git status
git add -A
git commit -m "Add safe YAM driver, 3D self-collision guard, and MacBook digital twin bridge"
git push
```

Then pull and rebuild ROS2 packages on the **Robot PC** over SSH:

```bash
# 3) SSH into Robot PC
ssh <robot-pc>

# 4) Pull latest code
cd ~/tetheria/tidyverse-hand   # (adjust to your repo path on Robot PC)
git pull

# 5) Rebuild only the updated ROS2 packages (strip conda first)
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true
source /opt/ros/humble/setup.bash
cd ros2
colcon build --symlink-install --packages-select robot_arms dragonbot_teleop aero_hand_open
source install/setup.bash
```

*(Optional: if you want on-device 3D self-collision inside `yam_safe_controller` in addition to the MacBook guard, install `pip install mujoco` in system Python on the Robot PC; otherwise it automatically falls back to joint-limit + speed-limit guards while the MacBook enforces full 3D mesh collision.)*

---

## 2. Physical Pre-Power & Boot Order

Before flipping power switches:
1. **Physical E-Stop** within immediate arm's reach.
2. **Clear 1.0 m radius** around the robot; **place the YAM arm gently near folded zero-joint home `[0, 0, 0, 0, 0, 0]`** (joint2 & joint3 resting near their lower stops, wrist pointing forward, no taut cables).
3. **TidyBot2 casters:** For first-ever caster offset verification (`ENCODER_MAGNET_OFFSETS`), prop the base on blocks or elevate casters off the ground until offsets are confirmed.
4. **Power-on sequence:**
   - Power on **Robot PC** and wait for Linux boot + SSH ready.
   - Verify battery voltage (`>= 11.5 V` for TidyBot2 TalonFX bus; 24 V for YAM arm).
   - Power on **YAM arm** (`can0`), **Aero Hand** (FTDI USB serial), and **TidyBot2 base** (Phoenix6 CAN).
5. **Verify hardware buses on Robot PC (read-only check):**
   ```bash
   # Bring up YAM CAN interface (1 Mbps)
   sudo ip link set can0 up type can bitrate 1000000
   ip -details link show can0

   # Find Aero Hand FTDI serial device
   ls -la /dev/serial/by-id/ | grep -i ftdi
   export RIGHT_PORT=/dev/serial/by-id/<your-aero-hand-ftdi-device>
   ```

---

## 3. Exact Process Launch Order (Staged, Safe Startup)

### Step A — Robot PC: Launch Hardware Drivers (One by One for First Bring-Up)

1. **Aero Hand driver** (stays idle on startup; publishes 100 Hz telemetry):
   ```bash
   export RIGHT_PORT=/dev/serial/by-id/<your-aero-hand-ftdi-device>
   bash scripts/hardware/02_aero_hand.sh
   ```
   Verify: `ros2 topic echo /right/actuator_states --once` (currents `< 300 mA`, temps `< 45 °C`).

2. **Safe YAM arm driver** (**NO jump on startup** — reads actual joint positions and holds them!):
   ```bash
   MAX_JOINT_VEL=0.30 bash scripts/hardware/01_yam_arm.sh
   ```
   Verify: `ros2 topic echo /yam/joint_states --once` (confirm all 6 finite angles match physical posture).

3. **TidyBot2 base ROS2 `/spacemouse/cmd_vel` driver** (your existing Robot-PC node):
   - Start it with conservative limits (`max_vel=(0.15, 0.15, 0.50)` for first calibration).
   - Remember: `base_controller.py` starts in `set_neutral()` until a command arrives.

4. **MacBook Digital Twin TCP-ROS2 Bridge** (binds `127.0.0.1:18765` only):
   ```bash
   bash scripts/hardware/03_mac_bridge.sh
   ```
   *(After Stage 0–3 calibration passes, you can launch panes 1–3 together with `bash scripts/hardware/launch_all.sh`.)*

### Step B — MacBook: Open SSH Tunnel & MuJoCo Studio Digital Twin

1. **Open SSH port-forward tunnel** (keep this terminal open on MacBook):
   ```bash
   ssh -N -L 18765:127.0.0.1:18765 <robot-pc>
   ```
2. **Launch MuJoCo Studio Digital Twin** on MacBook (`simulation/dragonbot_digital_twin/`):
   - Starts in **`OFFLINE / PREVIEW ONLY`** (`DISARMED`) mode.
   - Click **`Connect/Retry`** → status turns **`CONNECTED — PREVIEW ONLY`** with live latency (ms).

---

## 4. Step-by-Step Safety-Aware Calibration Sequence

### Stage 0 — Read-Only Telemetry Sync (Robot Does NOT Move)
- Keep **`DISARMED (Preview)`**.
- Click **`Sync Twin <- Real`** in MuJoCo Studio.
- Verify:
  - Does the 3D MuJoCo YAM arm match the physical arm's posture?
  - Does `Real sync delta` drop to `~0.0 deg`?
  - Does moving the physical **SpaceMouse** show live `(vx, vy, wz)` in Studio and move the digital twin base in the expected direction (`+vx` forward, `+vy` left, `+wz` CCW)?

### Stage 1 — Aero Hand Calibration (Arm Stays Still)
- With `Real sync delta < 2 deg` and `Self-Collision Guard: CLEAR`, click **`ARM REAL ROBOT`**.
- Click **`Open`** → verify all 5 fingers stay relaxed and open, `max current < 400 mA`.
- Slowly move **`Index`** slider `0.0 -> 0.5 -> 0.0`, then **`Thumb Abd`**, then **`Pre-Grasp`** and **`Pinch`**.
- **Abort rule:** Bridge auto-opens if any actuator `> 850 mA`; click **`DISARM`** if tendons click or bind.

### Stage 2 — YAM Arm Joint-by-Joint Sign, Zero & Wrist Calibration
- Keep **`Mode: Joint Jog (Calib)`** and **`Floor Margin 25mm (Calib)`**.
- Use **`+5° / -5°`** step buttons one joint at a time (`J1 -> J2 -> J3 -> J4 -> J5 -> J6`):
  - Confirm **direction matches MuJoCo 3D view** for every single joint!
  - At **`Home [0..0]`**, check physical Aero Hand orientation:
    - Expected (matching `dragonbot.xml`): **palm facing straight down (`-Z`)**, fingers forward (`+X`), thumb left (`+Y`).
    - If rotated by e.g. `±90°` or `180°`, record the offset so we update `aero_hand_mount` `quat` in `simulation/dragonbot/dragonbot.xml` once.
- Test **`Ready`** preset (`[0, 0.8, 1.2, -0.4, 0, 0]`) — observe smooth `<= 0.30 rad/s` motion and verify `Real sync delta` stays small.
- Test **`Mode: Cartesian IK`**: nudge `EE X/Y/Z` by `±3 cm` and verify the physical hand tracks the green 3D triad marker!
- Test **`Self-Collision Guard`**: try dragging `EE Z` down toward the base top plate or floor in **`PREVIEW`** first — verify `COLLISION GUARD BLOCKED` stops motion cleanly with `>= 15 mm` margin!

### Stage 3 — TidyBot2 Caster Offsets & Low-Speed Holonomic Check
- If `constants.py` still has `# TODO` on `ENCODER_MAGNET_OFFSETS`:
  - Align all 4 casters straight forward (`+X`), run `vehicle.get_encoder_offsets()`, and save the printed array into `constants.py`.
- Test gentle SpaceMouse / Gamepad inputs (`<= 0.15 m/s`): verify `+vx` forward, `+vy` strafe left, `+wz` CCW rotation match the MuJoCo digital twin.

### Stage 4 — Safe Teardown (NEVER Skip!)
1. In MuJoCo Studio, click **`Open`** (Aero Hand) and **`SAFE PARK [0..0]`**.
2. Wait until the physical arm smoothly settles at `[0, 0, 0, 0, 0, 0]`.
3. Click **`DISARM (Preview)`**.
4. On Robot PC, `Ctrl-C` `03_mac_bridge.sh`, `02_aero_hand.sh`, and `01_yam_arm.sh` (`yam_safe_controller` also auto-parks inside `SIGINT`/`finally:` if you forget!).
