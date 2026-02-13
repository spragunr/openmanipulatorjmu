#!/usr/bin/env python3
"""
simple_openmanipulator_x.py

Minimal-overhead controller for OpenCR + OpenManipulator-X using dynamixel_sdk.

Goals:
- first-year friendly API
- minimal ROS/MoveIt overhead (none)
- safe-ish defaults + helpful error messages
- SyncWrite for coordinated multi-joint motion

Tested assumptions:
- DYNAMIXEL Protocol 2.0
- Typical OpenCR device is /dev/ttyACM0 (but we auto-scan)
- Typical bus baud is 1,000,000 (but we auto-try several)
- OpenManipulator-X commonly uses IDs 11-15 (4 joints + gripper), but we can auto-detect
"""

from __future__ import annotations

import glob
import math
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from dynamixel_sdk import (  # type: ignore
    PortHandler,
    PacketHandler,
    GroupSyncWrite,
    GroupBulkRead,
    COMM_SUCCESS,
    DXL_LOBYTE,
    DXL_HIBYTE,
    DXL_LOWORD,
    DXL_HIWORD,
)


# ----------------------------
# Control table addresses (common across many X-series; works for XM/XL in practice)
# If your exact model differs, adjust here.
# ----------------------------
ADDR_TORQUE_ENABLE = 64  # 1 byte
ADDR_OPERATING_MODE = 11  # 1 byte (not used by default)
ADDR_GOAL_POSITION = 116  # 4 bytes
ADDR_PRESENT_POSITION = 132  # 4 bytes
ADDR_PROFILE_VELOCITY = 112  # 4 bytes (optional)
ADDR_PROFILE_ACCELERATION = 108  # 4 bytes (optional)

LEN_1 = 1
LEN_4 = 4

PROTOCOL_VERSION = 2.0


@dataclass(frozen=True)
class JointConfig:
    name: str
    dxl_id: int
    min_deg: float
    max_deg: float
    center_tick: int = 2048
    ticks_per_rev: int = 4096


def _deg_to_tick(
    deg: float, *, center_tick: int = 2048, ticks_per_rev: int = 4096
) -> int:
    # Map degrees to ticks with 0 deg at center_tick.
    # 360 deg corresponds to ticks_per_rev ticks.
    tick = int(round(center_tick + (deg / 360.0) * ticks_per_rev))
    # DYNAMIXEL single-turn position range is typically 0..4095
    return max(0, min(ticks_per_rev - 1, tick))


def _tick_to_deg(
    tick: int, *, center_tick: int = 2048, ticks_per_rev: int = 4096
) -> float:
    return ((tick - center_tick) / ticks_per_rev) * 360.0


def _port_candidates() -> List[str]:
    # Prioritize OpenCR-style /dev/ttyACM*, then common USB serial.
    acm = sorted(glob.glob("/dev/ttyACM*"))
    usb = sorted(glob.glob("/dev/ttyUSB*"))
    # If none found, still return some common guesses.
    if not acm and not usb:
        return ["/dev/ttyACM0", "/dev/ttyUSB0"]
    return acm + usb


class SimpleOpenManipulatorX:
    """
    Minimal wrapper around dynamixel_sdk for OpenManipulator-X-like setups.

    Usage:
        arm = SimpleOpenManipulatorX()
        arm.connect()
        arm.enable()
        arm.move_degrees([0, -30, 45, 10, 0], wait=True)  # (j1,j2,j3,j4,gripper)
        arm.disable()
        arm.close()
    """

    def __init__(
        self,
        port: Optional[str] = None,
        baud: Optional[int] = None,
        ids_hint: Optional[Sequence[int]] = None,
        verbose: bool = True,
    ) -> None:
        self.verbose = verbose
        self.packet = PacketHandler(PROTOCOL_VERSION)

        self.port_name = port
        self.baud = baud

        # Common OM-X IDs are often 11-15 (4 joints + gripper). We'll ping to confirm.
        self.ids_hint = list(ids_hint) if ids_hint is not None else [11, 12, 13, 14, 15]

        self.port: Optional[PortHandler] = None

        # Filled after connect()
        self.joints: List[JointConfig] = []
        self._syncwrite_goal: Optional[GroupSyncWrite] = None
        self._bulkread: Optional[GroupBulkRead] = None

    # ----------------------------
    # Connection / discovery
    # ----------------------------
    def connect(self) -> None:
        ports = [self.port_name] if self.port_name else _port_candidates()
        bauds = (
            [self.baud]
            if self.baud
            else [1_000_000, 57600, 115200, 2_000_000, 3_000_000]
        )

        last_error: Optional[str] = None
        for p in ports:
            for b in bauds:
                try:
                    if self._try_open(p, b):
                        # If open succeeded, discover IDs
                        found = self._discover_ids()
                        if not found:
                            self._log(
                                f"Opened {p} @ {b}, but no motors responded to ping."
                            )
                            self.close()
                            last_error = f"No motors responded on {p} @ {b}."
                            continue

                        self._setup_joint_defaults(found)
                        self._setup_groups()
                        self._log(f"Connected on {p} @ {b}. Motors: {found}")
                        return
                except Exception as e:
                    last_error = str(e)
                    self.close()

        msg = (
            "Failed to connect.\n"
            f"Tried ports: {ports}\n"
            f"Tried baud rates: {bauds}\n"
            f"Last error: {last_error}\n\n"
            "Common fixes:\n"
            "- Is the OpenCR showing up as /dev/ttyACM0? (check: ls /dev/ttyACM*)\n"
            "- Are you in the 'dialout' group? (sudo usermod -aG dialout $USER; log out/in)\n"
            "- Is ROS or another process already using the port?\n"
            "- Is the arm powered?\n"
        )
        raise RuntimeError(msg)

    def _try_open(self, port_name: str, baud: int) -> bool:
        ph = PortHandler(port_name)
        if not ph.openPort():
            return False
        if not ph.setBaudRate(baud):
            ph.closePort()
            return False
        self.port = ph
        self.port_name = port_name
        self.baud = baud
        return True

    def _discover_ids(self) -> List[int]:
        assert self.port is not None

        # First ping the common hint IDs, then (if needed) scan a broader small range.
        candidates = list(self.ids_hint)
        found: List[int] = []

        def ping_one(dxl_id: int) -> bool:
            model_number, comm_result, dxl_error = self.packet.ping(self.port, dxl_id)
            if comm_result != COMM_SUCCESS:
                return False
            if dxl_error != 0:
                # Motor replied but flagged something odd; still counts as present.
                return True
            return True

        for i in candidates:
            if ping_one(i):
                found.append(i)

        if found:
            return found

        # Fallback: quick scan (keep range small for classroom friendliness)
        for i in range(1, 21):
            if ping_one(i):
                found.append(i)
        return found

    def _setup_joint_defaults(self, ids: List[int]) -> None:
        # Provide friendly names and conservative-ish default degree limits.
        # These limits are NOT guaranteed for every build; they’re mainly to prevent wild inputs.
        # You can tighten/adjust after a quick empirical check.
        names = ["joint1", "joint2", "joint3", "joint4", "gripper"]

        default_limits = [
            (-170, 170),  # joint1 base yaw
            (-120, 120),  # joint2 shoulder
            (-120, 120),  # joint3 elbow
            (-170, 170),  # joint4 wrist
            (-20, 60),  # gripper-ish (often small range); adjust to taste
        ]

        joints: List[JointConfig] = []
        for idx, dxl_id in enumerate(ids[:5]):
            name = names[idx] if idx < len(names) else f"joint{idx+1}"
            mn, mx = default_limits[idx] if idx < len(default_limits) else (-170, 170)
            joints.append(JointConfig(name=name, dxl_id=dxl_id, min_deg=mn, max_deg=mx))

        self.joints = joints

    def _setup_groups(self) -> None:
        assert self.port is not None
        self._syncwrite_goal = GroupSyncWrite(
            self.port, self.packet, ADDR_GOAL_POSITION, LEN_4
        )
        self._bulkread = GroupBulkRead(self.port, self.packet)

        # Register bulk-read params for present position
        for j in self.joints:
            ok = self._bulkread.addParam(j.dxl_id, ADDR_PRESENT_POSITION, LEN_4)
            if not ok:
                raise RuntimeError(f"BulkRead addParam failed for ID {j.dxl_id}")

    # ----------------------------
    # High-level student API
    # ----------------------------
    def enable(self) -> None:
        """Torque-enable all joints."""
        for j in self.joints:
            self._write1(j.dxl_id, ADDR_TORQUE_ENABLE, 1)
        self._log("Torque enabled.")

    def disable(self) -> None:
        """Torque-disable all joints."""
        for j in self.joints:
            self._write1(j.dxl_id, ADDR_TORQUE_ENABLE, 0)
        self._log("Torque disabled.")

    def set_profile(self, velocity: int = 50, acceleration: int = 10) -> None:
        """
        Optional smoothing. Values are in the DYNAMIXEL's internal units.
        These defaults are intentionally modest.
        """
        if velocity < 0 or acceleration < 0:
            raise ValueError("velocity and acceleration must be >= 0")

        for j in self.joints:
            self._write4(j.dxl_id, ADDR_PROFILE_ACCELERATION, acceleration)
            self._write4(j.dxl_id, ADDR_PROFILE_VELOCITY, velocity)

        # Read back from the first joint to detect cases where another controller/firmware
        # overwrites the profile, or where 0 means "unlimited" on your model.
        try:
            v_rb, a_rb = self.get_profile()
            self._log(
                f"Profile set: velocity={velocity}, acceleration={acceleration} (readback v={v_rb}, a={a_rb})"
            )
        except Exception:
            self._log(f"Profile set: velocity={velocity}, acceleration={acceleration}")

    def get_profile(self) -> Tuple[int, int]:
        """Return (velocity, acceleration) profile values read from the first discovered joint."""
        if not self.joints:
            raise RuntimeError("No joints discovered.")
        dxl_id = self.joints[0].dxl_id
        a = self._read4(dxl_id, ADDR_PROFILE_ACCELERATION)
        v = self._read4(dxl_id, ADDR_PROFILE_VELOCITY)
        return int(v), int(a)

    def move_degrees(
        self,
        degrees: Sequence[float],
        *,
        wait: bool = False,
        tol_deg: float = 2.0,
        duration_s: Optional[float] = None,
        rate_hz: float = 50.0,
    ) -> None:
        """
        Command joints to target angles in degrees, using SyncWrite.
        `degrees` should match the number of discovered joints (typically 5).
        """
        if not self._syncwrite_goal:
            raise RuntimeError("Not connected. Call connect() first.")

        if len(degrees) != len(self.joints):
            raise ValueError(
                f"Expected {len(self.joints)} joint values, got {len(degrees)}."
            )

        # If duration_s is provided, interpolate in software.
        # This reliably slows motion even if motor-side profile registers are ignored/overwritten.
        if duration_s is not None:
            dur = float(duration_s)
            if dur <= 0:
                raise ValueError("duration_s must be > 0")
            if rate_hz <= 0:
                raise ValueError("rate_hz must be > 0")

            start_deg = self.read_degrees()
            steps = max(1, int(round(dur * rate_hz)))
            dt = 1.0 / rate_hz
            for i in range(1, steps + 1):
                alpha = i / steps
                inter: List[float] = []
                for s, t in zip(start_deg, degrees):
                    inter.append((1.0 - alpha) * float(s) + alpha * float(t))
                self._move_degrees_once(inter)
                time.sleep(dt)
        else:
            self._move_degrees_once(degrees)

        if wait:
            self.wait_until_reached(degrees, tol_deg=tol_deg)

    def _move_degrees_once(self, degrees: Sequence[float]) -> None:
        """Single SyncWrite move (no interpolation, no waiting)."""
        if not self._syncwrite_goal:
            raise RuntimeError("Not connected. Call connect() first.")

        self._syncwrite_goal.clearParam()
        for j, deg in zip(self.joints, degrees):
            clamped = max(j.min_deg, min(j.max_deg, float(deg)))
            tick = _deg_to_tick(
                clamped, center_tick=j.center_tick, ticks_per_rev=j.ticks_per_rev
            )
            param = [
                DXL_LOBYTE(DXL_LOWORD(tick)),
                DXL_HIBYTE(DXL_LOWORD(tick)),
                DXL_LOBYTE(DXL_HIWORD(tick)),
                DXL_HIBYTE(DXL_HIWORD(tick)),
            ]
            ok = self._syncwrite_goal.addParam(j.dxl_id, bytes(param))
            if not ok:
                raise RuntimeError(f"SyncWrite addParam failed for ID {j.dxl_id}")

        comm_result = self._syncwrite_goal.txPacket()
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(self.packet.getTxRxResult(comm_result))

    def command_degrees(self, degrees: Sequence[float]) -> None:
        """Command a single target (degrees) for all joints (one SyncWrite).

        This is the most minimal "send a pose" API: it does not interpolate and does not wait.
        """
        if len(degrees) != len(self.joints):
            raise ValueError(
                f"Expected {len(self.joints)} joint values, got {len(degrees)}."
            )
        self._move_degrees_once(degrees)

    def read_degrees(self) -> List[float]:
        """Read present positions (degrees) for all joints via BulkRead."""
        ticks = self._read_present_ticks()
        degs: List[float] = []
        for j, t in zip(self.joints, ticks):
            degs.append(
                _tick_to_deg(
                    t, center_tick=j.center_tick, ticks_per_rev=j.ticks_per_rev
                )
            )
        return degs

    def wait_until_reached(
        self,
        target_degrees: Sequence[float],
        *,
        tol_deg: float = 2.0,
        timeout_s: float = 10.0,
    ) -> None:
        """Poll until all joints are within tolerance of target (in degrees)."""
        if len(target_degrees) != len(self.joints):
            raise ValueError(
                f"Expected {len(self.joints)} target values, got {len(target_degrees)}."
            )

        # Clamp target the same way we clamp on command
        tgt = []
        for j, d in zip(self.joints, target_degrees):
            tgt.append(max(j.min_deg, min(j.max_deg, float(d))))

        start = time.time()
        while True:
            cur = self.read_degrees()
            done = True
            for c, t in zip(cur, tgt):
                if abs(c - t) > tol_deg:
                    done = False
                    break
            if done:
                return
            if time.time() - start > timeout_s:
                self._log("Warning: wait_until_reached timed out.")
                return
            time.sleep(0.02)  # 50 Hz polling

    def close(self) -> None:
        if self.port is not None:
            try:
                self.port.closePort()
            except Exception:
                pass
        self.port = None
        self._syncwrite_goal = None
        self._bulkread = None

    # ----------------------------
    # Low-level helpers
    # ----------------------------
    def _write1(self, dxl_id: int, addr: int, value: int) -> None:
        assert self.port is not None
        comm_result, dxl_error = self.packet.write1ByteTxRx(
            self.port, dxl_id, addr, value
        )
        self._check(comm_result, dxl_error)

    def _write4(self, dxl_id: int, addr: int, value: int) -> None:
        assert self.port is not None
        comm_result, dxl_error = self.packet.write4ByteTxRx(
            self.port, dxl_id, addr, int(value)
        )
        self._check(comm_result, dxl_error)

    def _read4(self, dxl_id: int, addr: int) -> int:
        assert self.port is not None
        value, comm_result, dxl_error = self.packet.read4ByteTxRx(
            self.port, dxl_id, addr
        )
        self._check(comm_result, dxl_error)
        return int(value)

    def _read_present_ticks(self) -> List[int]:
        if not self._bulkread:
            raise RuntimeError("Not connected. Call connect() first.")

        # Trigger bulk read
        comm_result = self._bulkread.txRxPacket()
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(self.packet.getTxRxResult(comm_result))

        ticks: List[int] = []
        for j in self.joints:
            ok = self._bulkread.isAvailable(j.dxl_id, ADDR_PRESENT_POSITION, LEN_4)
            if not ok:
                raise RuntimeError(f"BulkRead data not available for ID {j.dxl_id}")

            t = self._bulkread.getData(j.dxl_id, ADDR_PRESENT_POSITION, LEN_4)
            ticks.append(int(t))
        return ticks

    def _check(self, comm_result: int, dxl_error: int) -> None:
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(self.packet.getTxRxResult(comm_result))
        if dxl_error != 0:
            raise RuntimeError(self.packet.getRxPacketError(dxl_error))

    def _log(self, msg: str) -> None:
        if self.verbose:
            print(msg)


# ----------------------------
# Tiny CLI for demos / students
# ----------------------------
def main() -> int:
    arm = SimpleOpenManipulatorX(verbose=True)
    try:
        arm.connect()
        arm.enable()
        # Duration-based motion (software interpolation) is the most reliable speed control.
        # Set to None to disable and rely only on motor profile settings.
        default_move_time_s = 2.0
        move_time_s: Optional[float] = default_move_time_s

        print("\nDiscovered joints:")
        for j in arm.joints:
            print(f"  {j.name}: ID {j.dxl_id}, limits [{j.min_deg}, {j.max_deg}] deg")

        print("\nCommands:")
        print(
            "  pose d1 d2 d3 d4 [d5]    -> move joints in degrees (gripper optional if present)"
        )
        print(
            "  speed s                  -> scale speed (e.g. 0.5 slower, 1.0 default, 2.0 faster)"
        )
        print(
            "  profile v a              -> set raw profile velocity/acceleration (advanced; may be ignored)"
        )
        print(
            "  time t                   -> set move duration seconds (e.g. time 3.0); 'time 0' disables"
        )
        print("  read                      -> print current joint degrees")
        print("  home                      -> move to a default home pose")
        print("  quit                      -> exit\n")

        # A mild “home” pose (edit for your robot)
        home = [0.0, -30.0, 45.0, 0.0]
        if len(arm.joints) >= 5:
            home.append(0.0)

        while True:
            cmd = input("arm> ").strip()
            if not cmd:
                continue
            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "read":
                degs = arm.read_degrees()
                print(
                    "  "
                    + "  ".join(f"{j.name}:{d:+.1f}°" for j, d in zip(arm.joints, degs))
                )
                continue
            if cmd.startswith("speed "):
                parts = cmd.split()
                if len(parts) != 2:
                    print("Usage: speed 0.5")
                    continue
                try:
                    s = float(parts[1])
                except ValueError:
                    print("Bad number. Example: speed 0.5")
                    continue

                # Interpret speed as: 0.5 => half-speed (double the duration).
                s = max(0.05, min(5.0, s))
                if move_time_s is None:
                    move_time_s = default_move_time_s
                move_time_s = max(0.1, min(20.0, float(move_time_s) / s))
                print(f"  speed={s:.2f} -> move_time_s={move_time_s:.2f}")
                continue
            if cmd.startswith("profile "):
                parts = cmd.split()
                if len(parts) != 3:
                    print("Usage: profile 20 5")
                    continue
                try:
                    v = int(parts[1])
                    a = int(parts[2])
                except ValueError:
                    print("Bad integers. Example: profile 20 5")
                    continue
                arm.set_profile(velocity=v, acceleration=a)
                print(f"  profile -> velocity={v}, acceleration={a}")
                continue
            if cmd.startswith("time "):
                parts = cmd.split()
                if len(parts) != 2:
                    print("Usage: time 3.0")
                    continue
                try:
                    t = float(parts[1])
                except ValueError:
                    print("Bad number. Example: time 3.0")
                    continue
                if t <= 0:
                    move_time_s = None
                    print("  move timing disabled (motor profiles only)")
                else:
                    move_time_s = max(0.1, min(20.0, t))
                    print(f"  move_time_s={move_time_s:.2f}")
                continue
            if cmd == "home":
                arm.move_degrees(home, wait=True, duration_s=move_time_s)
                continue
            if cmd.startswith("pose "):
                parts = cmd.split()
                try:
                    vals = [float(x) for x in parts[1:]]
                except ValueError:
                    print("Bad number. Example: pose 0 -30 45 0 0")
                    continue
                # If gripper missing, allow 4 numbers even if 5 joints exist (we keep gripper unchanged)
                if len(vals) == len(arm.joints):
                    targets = vals
                elif len(vals) == 4 and len(arm.joints) == 5:
                    cur = arm.read_degrees()
                    targets = vals + [cur[4]]
                else:
                    print(
                        f"Expected {len(arm.joints)} values (or 4 if you want to leave gripper alone)."
                    )
                    continue
                arm.move_degrees(targets, wait=True, duration_s=move_time_s)
                continue

            print("Unknown command.")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            # Best-effort safe shutdown
            arm.disable()
        except Exception:
            pass
        arm.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
