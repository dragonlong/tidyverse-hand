# Dragonbot Mac-Terminal Quick Start

> Everything you need to power on, connect, test, and safely shut down Dragonbot — **all from your MacBook terminal** (`cd /Users/xiaolongli/projects/code/tidyverse-hand`).

---

## 0. Physical Pre-Power Check
- Rest the **YAM arm near folded zero home `[0, 0, 0, 0, 0, 0]`** with no taut hand/camera cables.
- Keep the **YAM arm physical E-stop** within immediate reach.
- If using the mobile base: clear **>= 1.0 m of floor space** around Dragonbot *(the TidyBot2 base has **no hardware E-stop**)*.
- Power on Robot PC (`dragonx-MINI-S.local`), YAM arm (24 V), Aero Hand, and TidyBot2 base (`>= 11.5 V`).

---

## 1. Activate Serial-Locked CAN Buses *(Once per Robot-PC Reboot)*
Run directly from your Mac terminal:

```bash
ssh -t dragonx@dragonx-MINI-S.local "sudo bash ~/tetheria/tidyverse-hand/scripts/hardware/setup_can_by_serial.sh"
```

- Sets `can0` (**CANivore DragonDrive**) to **CAN-FD `1M/2M`, `mtu 72`** and `can_yam` (**YAM canable2**) to **`1 Mbps`**.
- **Safety rule:** Never run this while `yam_safe_controller` is actively holding an elevated arm!

---

## 2. Passive Read-Only Health Check *(Zero Torque, Zero Motion)*
```bash
bash scripts/hardware/start_dragonbot_mac.sh --check-only
```

Verify all 3 sections pass:
- `can0` UP (`mtu 72`) & `can_yam` UP, Aero Hand serial port found.
- YAM 6 motors live (`~20 °C`, near `[0..0]`).
- TidyBot2 8 TalonFX (`>= 11.5 V`, `status=OK`) & 4 CANcoders (`status=OK`).

---

## 3. One-Click Start *(Robot PC + SSH Tunnel + MuJoCo Studio)*
```bash
# Safe default — Arm + Hand + Studio only (Mobile Base stays OFF):
bash scripts/hardware/start_dragonbot_mac.sh

# Full robot incl. Mobile Base (confirm >= 1 m clear floor first!):
bash scripts/hardware/start_dragonbot_mac.sh --with-base
```

*(Optional faster arm speed after calibration: prepend `MAX_JOINT_VEL=0.40`.)*

---

## 4. Operate & Test in MuJoCo Studio (`http://127.0.0.1:8080`)
1. Check header shows **`CONNECTED — PREVIEW ONLY`** (green) and **`Self-Collision Guard: CLEAR`** (green).
2. Click **`Sync Twin <- Real`** (verify `Real sync delta < 2 deg`).
3. Click **`ARM REAL ROBOT`** (green button switches to orange `* ARMED -> Click to DISARM`).
4. **Test safely:**
   - **Aero Hand:** Click `Open`, `Pre-Grasp`, `Pinch`, or move sliders (normal peak `< 500 mA`, idle `< 250 mA`).
   - **YAM Arm:** Start in `* Mode: Joint Jog (Calib)` with `-5 deg / +5 deg` or `Ready`, or switch to `* Mode: Cartesian IK`.
   - **Mobile Base (Mac SpaceMouse):** Keep **`Enable SpaceMouse`** and **`L-Btn Deadman (Real)`** checked, start at `SM Max XY = 0.12 m/s`, hold **Left button** to nudge (`vx / vy / wz`), and release (or tap **Right button**) for instant stop (`~0.25 s` auto-neutral).

---

## 5. Safe Exit *(NEVER Skip!)*
1. In **MuJoCo Studio**:
   - Click **`Open`** (Aero Hand).
   - Click **`SAFE PARK [0..0]`** and wait until the physical YAM arm finishes settling at `[0..0]`.
   - Click **`DISARM`** (orange button turns back to green `ARM REAL ROBOT`).
2. Stop Studio (`Ctrl+C` in the Mac terminal), then run the drop-proof shutdown:
   ```bash
   bash scripts/hardware/start_dragonbot_mac.sh --stop
   ```
3. Wait for `[OK] Shutdown complete`, then power off the arm and base supplies.

---

## Local Progress Dashboard & Docs
```bash
python3 -m http.server 8090 --directory docs
# Open http://127.0.0.1:8090/dashboard.html
```
- Full reference & next-phase roadmap: [`docs/hardware_bringup_and_calibration_runbook.md`](hardware_bringup_and_calibration_runbook.md)
- Fresh-session verified context: [`docs/KNOWLEDGE_BASE.md`](KNOWLEDGE_BASE.md)
- Failure/fix ledger: [`docs/LESSONS_LEARNED.md`](LESSONS_LEARNED.md)
