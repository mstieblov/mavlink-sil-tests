"""Reusable pymavlink client compatible with both the local sim and ArduPilot/PX4 SITL."""

from __future__ import annotations

import time
from typing import Callable

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from mavlink_sil.sim import COPTER_MODES, MODE_BY_ID


class MavlinkVehicleClient:
    """Thin GCS-side client for scripting SIL assertions with ``pymavlink``."""

    def __init__(
        self,
        listen_endpoint: str = "udpin:127.0.0.1:14551",
        target_endpoint: str = "udpout:127.0.0.1:14550",
        gcs_system_id: int = 255,
    ) -> None:
        self._rx = mavutil.mavlink_connection(
            listen_endpoint, source_system=gcs_system_id, source_component=190
        )
        self._tx = mavutil.mavlink_connection(
            target_endpoint, source_system=gcs_system_id, source_component=190
        )

    def close(self) -> None:
        self._rx.close()
        self._tx.close()

    def send_gcs_heartbeat(self) -> None:
        self._tx.mav.heartbeat_send(
            mavlink2.MAV_TYPE_GCS,
            mavlink2.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavlink2.MAV_STATE_ACTIVE,
        )

    def wait_for(self, msg_type: str, timeout: float = 2.0) -> object:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            msg = self._rx.recv_match(type=msg_type, blocking=True, timeout=0.1)
            if msg is not None:
                return msg
        raise TimeoutError(f"Timed out waiting for MAVLink {msg_type}")

    def current_state(self, timeout: float = 2.0) -> tuple[str, bool]:
        """Return ``(mode_name, is_armed)`` from the next HEARTBEAT."""
        hb = self.wait_for("HEARTBEAT", timeout=timeout)
        mode_name = MODE_BY_ID.get(int(hb.custom_mode), f"UNKNOWN({hb.custom_mode})")
        armed = bool(int(hb.base_mode) & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)
        return mode_name, armed

    def wait_until(
        self,
        predicate: Callable[[], bool],
        timeout: float = 2.5,
        keep_heartbeat: bool = False,
    ) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if keep_heartbeat:
                self.send_gcs_heartbeat()
            if predicate():
                return True
            time.sleep(0.05)
        return False

    def set_mode(self, mode_name: str, timeout: float = 2.0) -> int:
        mode_id = COPTER_MODES[mode_name]
        self._tx.mav.command_long_send(
            1, 1, mavlink2.MAV_CMD_DO_SET_MODE, 0,
            mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id, 0, 0, 0, 0, 0,
        )
        ack = self.wait_for("COMMAND_ACK", timeout=timeout)
        return int(ack.result)

    def arm(self, want_arm: bool = True, timeout: float = 2.0) -> int:
        self._tx.mav.command_long_send(
            1, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0 if want_arm else 0.0, 0, 0, 0, 0, 0, 0,
        )
        ack = self.wait_for("COMMAND_ACK", timeout=timeout)
        return int(ack.result)

    def takeoff(self, alt_m: float, timeout: float = 2.0) -> int:
        self._tx.mav.command_long_send(
            1, 1, mavlink2.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, alt_m,
        )
        ack = self.wait_for("COMMAND_ACK", timeout=timeout)
        return int(ack.result)

    def altitude_m(self, timeout: float = 2.0) -> float:
        msg = self.wait_for("GLOBAL_POSITION_INT", timeout=timeout)
        return float(msg.relative_alt) / 1000.0
