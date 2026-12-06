#!/usr/bin/env python3
"""Bluetooth LE scanner & channel/power manager for SteamVR Base Station 2.0 (LHB-*).

Lets you detect all 4 HTC Vive / Valve Base Station 2.0 units over macOS CoreBluetooth,
inspect their current optical channels (1..16), assign unique non-colliding channels
(1, 2, 3, 4) wirelessly with zero paperclip poking, blink a station's LED to identify it,
and wake/sleep all stations in one command.

Usage:
  python scripts/hardware/vive_basestation_ble.py --scan
  python scripts/hardware/vive_basestation_ble.py --assign-channels
  python scripts/hardware/vive_basestation_ble.py --identify LHB-A904DCFA
  python scripts/hardware/vive_basestation_ble.py --wake
  python scripts/hardware/vive_basestation_ble.py --sleep
"""

from __future__ import annotations

import argparse
import asyncio
from typing import Any

from bleak import BleakClient, BleakScanner

# SteamVR Base Station 2.0 GATT characteristics (Valve Lighthouse V2 BLE protocol)
CH_UUID = "00001524-1212-efde-1523-785feabcd124"       # Read/write/notify 1-byte channel (1..16)
PWR_UUID = "00001525-1212-efde-1523-785feabcd124"      # Write-only: 0x00=sleep, 0x01=wake, 0x02=standby
IDENT_UUID = "00008421-1212-efde-1523-785feabcd124"    # Write-only: 0x01 to flash white LED


async def discover_stations(timeout: float = 5.0) -> list[Any]:
  devs = await BleakScanner.discover(timeout=timeout)
  lhbs = [d for d in devs if (d.name or "").startswith("LHB-")]
  return sorted(lhbs, key=lambda d: d.name or "")


async def read_station_info(dev: Any) -> dict[str, Any]:
  info: dict[str, Any] = {"name": dev.name, "address": dev.address, "channel": None, "error": None}
  try:
    async with BleakClient(dev, timeout=6.0) as client:
      ch_b = await client.read_gatt_char(CH_UUID)
      info["channel"] = int(ch_b[0]) if ch_b else None
  except Exception as exc:
    info["error"] = str(exc)
  return info


async def cmd_scan(timeout: float) -> int:
  stations = await discover_stations(timeout)
  print(f"[ViveBLE] Found {len(stations)} SteamVR Base Station 2.0 unit(s):")
  channels_seen: dict[int, list[str]] = {}
  for dev in stations:
    info = await read_station_info(dev)
    ch = info["channel"]
    if ch is not None:
      channels_seen.setdefault(ch, []).append(info["name"])
    err_str = f"  ERR={info['error']}" if info["error"] else ""
    print(f"  {info['name']}  channel={ch}  addr={info['address']}{err_str}")

  collisions = {ch: names for ch, names in channels_seen.items() if len(names) > 1}
  if collisions:
    print("[ViveBLE] WARNING — Channel collision(s) detected:")
    for ch, names in sorted(collisions.items()):
      print(f"  Channel {ch}: {', '.join(names)}")
  elif stations:
    print("[ViveBLE] OK — All detected Base Stations are on unique channels!")
  return 0


async def cmd_assign_channels(timeout: float, start_ch: int = 1) -> int:
  stations = await discover_stations(timeout)
  if not stations:
    print("[ViveBLE] No LHB-* Base Station 2.0 devices found over BLE.")
    return 1

  print(f"[ViveBLE] Assigning unique channels {start_ch}..{start_ch + len(stations) - 1} to {len(stations)} station(s):")
  for idx, dev in enumerate(stations):
    target_ch = start_ch + idx
    try:
      async with BleakClient(dev, timeout=6.0) as client:
        old_b = await client.read_gatt_char(CH_UUID)
        old_ch = int(old_b[0]) if old_b else -1
        if old_ch != target_ch:
          await client.write_gatt_char(CH_UUID, bytes([target_ch]), response=True)
          await asyncio.sleep(0.3)
          new_b = await client.read_gatt_char(CH_UUID)
          new_ch = int(new_b[0]) if new_b else -1
          print(f"  {dev.name}: ch {old_ch} -> ch {new_ch} {'OK' if new_ch == target_ch else 'MISMATCH!'}")
        else:
          print(f"  {dev.name}: already ch {target_ch} OK")
    except Exception as exc:
      print(f"  {dev.name}: FAILED ({exc})")
  return 0


async def cmd_identify(target_name: str, timeout: float) -> int:
  stations = await discover_stations(timeout)
  matches = [d for d in stations if target_name.upper() in (d.name or "").upper()]
  if not matches:
    print(f"[ViveBLE] Station matching '{target_name}' not found.")
    return 1
  for dev in matches:
    async with BleakClient(dev, timeout=6.0) as client:
      await client.write_gatt_char(IDENT_UUID, b"\x01", response=True)
      print(f"[ViveBLE] Flashed white identify LED on {dev.name}!")
  return 0


async def cmd_power(wake: bool, timeout: float) -> int:
  stations = await discover_stations(timeout)
  val = b"\x01" if wake else b"\x00"
  action = "WAKE" if wake else "SLEEP"
  for dev in stations:
    try:
      async with BleakClient(dev, timeout=6.0) as client:
        await client.write_gatt_char(PWR_UUID, val, response=True)
        print(f"  {dev.name}: sent {action}")
    except Exception as exc:
      print(f"  {dev.name}: {action} failed ({exc})")
  return 0


def parse_args() -> argparse.Namespace:
  p = argparse.ArgumentParser(description="SteamVR Base Station 2.0 BLE manager.")
  p.add_argument("--scan", action="store_true", help="Scan and display all Base Stations and channels.")
  p.add_argument("--assign-channels", action="store_true", help="Assign unique channels 1..N over BLE.")
  p.add_argument("--start-ch", type=int, default=1, help="Starting channel number (default: 1).")
  p.add_argument("--identify", type=str, default="", help="Blink white LED on matching LHB-XXXXXXXX.")
  p.add_argument("--wake", action="store_true", help="Wake all discovered Base Stations.")
  p.add_argument("--sleep", action="store_true", help="Put all discovered Base Stations to sleep.")
  p.add_argument("--timeout", type=float, default=5.0, help="BLE scan duration in seconds.")
  return p.parse_args()


def main() -> int:
  args = parse_args()
  if args.assign_channels:
    return asyncio.run(cmd_assign_channels(args.timeout, args.start_ch))
  if args.identify:
    return asyncio.run(cmd_identify(args.identify, args.timeout))
  if args.wake:
    return asyncio.run(cmd_power(True, args.timeout))
  if args.sleep:
    return asyncio.run(cmd_power(False, args.timeout))
  return asyncio.run(cmd_scan(args.timeout))


if __name__ == "__main__":
  raise SystemExit(main())
