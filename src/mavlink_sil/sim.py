"""Minimal headless MAVLink v2 vehicle simulator over real UDP sockets.

Speaks genuine ``pymavlink`` ArduCopter-dialect messages so tests exercise the
real wire protocol (serialization, heartbeats, COMMAND_ACK, modes, failsafes).
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

# Standard ArduCopter custom_mode IDs
COPTER_MODES: dict[str, int] = {
    "STABILIZE": 0,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "LAND": 9,
}
MODE_BY_ID: dict[int, str] = {v: k for k, v in COPTER_MODES.items()}


@dataclass
class FaultState:
    """Injectable hardware/link faults for SIL regression testing."""

    gps_fix_type: int = 3  # 3 = 3D fix, 0 = no GPS
    battery_remaining: int = 100  # percent [0..100]
    gcs_timeout_sec: float = 0.6  # short timeout for fast deterministic tests


class MavlinkSimVehicle:
    """Background UDP MAVLink v2 vehicle implementing basic flight-mode & failsafes."""

    def __init__(
        self,
        listen_port: int = 14550,
        target_port: int = 14551,
        host: str = "127.0.0.1",
        gcs_timeout_sec: float = 0.6,
    ) -> None:
        self.host = host
        self.listen_port = listen_port
        self.target_port = target_port

        self.mode: str = "STABILIZE"
        self.armed: bool = False
        self.alt_m: float = 0.0
        self.target_alt_m: float = 0.0
        self.faults = FaultState(gcs_timeout_sec=gcs_timeout_sec)

        self._last_gcs_hb: float = time.monotonic()
        self._saw_gcs_hb: bool = False
        self._running = False
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._conn: mavutil.mavfile | None = None

    def start(self) -> None:
        self._conn = mavutil.mavlink_connection(
            f"udpin:{self.host}:{self.listen_port}",
            source_system=1,
            source_component=1,
            autoreconnect=False,
        )
        # Also prepare outbound target address (GCS listens on target_port)
        self._out = mavutil.mavlink_connection(
            f"udpout:{self.host}:{self.target_port}",
            source_system=1,
            source_component=1,
        )
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._conn is not None:
            self._conn.close()
        if hasattr(self, "_out") and self._out is not None:
            self._out.close()

    # Fault-injection helpers
    def set_gps_fix(self, fix_type: int) -> None:
        with self._lock:
            self.faults.gps_fix_type = fix_type

    def set_battery(self, remaining_pct: int) -> None:
        with self._lock:
            self.faults.battery_remaining = max(0, min(100, remaining_pct))

    def _send_ack(self, command: int, result: int) -> None:
        self._out.mav.command_ack_send(command, result)

    def _handle_message(self, msg: object) -> None:
        mtype = msg.get_type()
        now = time.monotonic()

        if mtype == "HEARTBEAT":
            # Only treat GCS heartbeats (ignore self)
            if msg.get_srcSystem() != 1:
                with self._lock:
                    self._last_gcs_hb = now
                    self._saw_gcs_hb = True
            return

        if mtype == "SET_MODE":
            custom_mode = int(getattr(msg, "custom_mode", -1))
            if custom_mode in MODE_BY_ID:
                with self._lock:
                    self.mode = MODE_BY_ID[custom_mode]
            return

        if mtype == "COMMAND_LONG":
            cmd = int(msg.command)
            with self._lock:
                if cmd == mavlink2.MAV_CMD_COMPONENT_ARM_DISARM:
                    want_arm = bool(round(msg.param1))
                    if want_arm:
                        # Refuse arming in GPS-dependent modes without 3D fix
                        if self.mode in ("GUIDED", "AUTO", "LOITER") and self.faults.gps_fix_type < 3:
                            self._send_ack(cmd, mavlink2.MAV_RESULT_DENIED)
                            return
                        self.armed = True
                    else:
                        self.armed = False
                        self.target_alt_m = 0.0
                    self._send_ack(cmd, mavlink2.MAV_RESULT_ACCEPTED)
                    return

                if cmd == mavlink2.MAV_CMD_DO_SET_MODE:
                    custom_mode = int(round(msg.param2))
                    if custom_mode in MODE_BY_ID:
                        self.mode = MODE_BY_ID[custom_mode]
                        self._send_ack(cmd, mavlink2.MAV_RESULT_ACCEPTED)
                    else:
                        self._send_ack(cmd, mavlink2.MAV_RESULT_UNSUPPORTED)
                    return

                if cmd == mavlink2.MAV_CMD_NAV_TAKEOFF:
                    if not self.armed or self.mode != "GUIDED" or self.faults.gps_fix_type < 3:
                        self._send_ack(cmd, mavlink2.MAV_RESULT_DENIED)
                        return
                    self.target_alt_m = max(0.0, float(msg.param7))
                    self._send_ack(cmd, mavlink2.MAV_RESULT_ACCEPTED)
                    return

                self._send_ack(cmd, mavlink2.MAV_RESULT_UNSUPPORTED)

    def _step_failsafes_and_physics(self, dt: float, now: float) -> None:
        with self._lock:
            # 1. Link-loss (GCS heartbeat timeout) -> RTL when armed
            if (
                self.armed
                and self._saw_gcs_hb
                and (now - self._last_gcs_hb) > self.faults.gcs_timeout_sec
                and self.mode not in ("RTL", "LAND")
            ):
                self.mode = "RTL"

            # 2. Low-battery failsafe -> RTL when armed
            if (
                self.armed
                and self.faults.battery_remaining <= 15
                and self.mode not in ("RTL", "LAND")
            ):
                self.mode = "RTL"

            # 3. GPS-loss failsafe while airborne in GPS-dependent mode -> LAND
            if (
                self.armed
                and self.alt_m > 0.5
                and self.faults.gps_fix_type < 3
                and self.mode in ("GUIDED", "AUTO", "LOITER", "RTL")
            ):
                self.mode = "LAND"

            # Simple vertical kinematics
            if self.armed:
                if self.mode in ("LAND", "RTL"):
                    self.alt_m = max(0.0, self.alt_m - 6.0 * dt)
                elif self.alt_m < self.target_alt_m:
                    self.alt_m = min(self.target_alt_m, self.alt_m + 10.0 * dt)
            else:
                self.alt_m = 0.0

    def _emit_telemetry(self) -> None:
        with self._lock:
            custom_mode = COPTER_MODES[self.mode]
            base_mode = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if self.armed:
                base_mode |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
            alt_mm = int(round(self.alt_m * 1000.0))
            fix_type = self.faults.gps_fix_type
            batt_pct = self.faults.battery_remaining

        self._out.mav.heartbeat_send(
            mavlink2.MAV_TYPE_QUADROTOR,
            mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode,
            custom_mode,
            mavlink2.MAV_STATE_ACTIVE if self.armed else mavlink2.MAV_STATE_STANDBY,
        )
        self._out.mav.global_position_int_send(
            0, 504501000, 305234000, alt_mm, alt_mm, 0, 0, 0, 0
        )
        self._out.mav.gps_raw_int_send(
            0, fix_type, 504501000, 305234000, alt_mm, 100, 100, 0, 0, 10 if fix_type >= 3 else 0
        )
        self._out.mav.sys_status_send(0, 0, 0, 0, 15200, -1, batt_pct, 0, 0, 0, 0, 0, 0)

    def _loop(self) -> None:
        assert self._conn is not None
        last_step = time.monotonic()
        last_telem = 0.0
        while self._running:
            msg = self._conn.recv_match(blocking=True, timeout=0.02)
            if msg is not None:
                self._handle_message(msg)
            now = time.monotonic()
            dt = max(0.0, now - last_step)
            last_step = now
            self._step_failsafes_and_physics(dt, now)
            if (now - last_telem) >= 0.05:  # 20 Hz telemetry
                self._emit_telemetry()
                last_telem = now
