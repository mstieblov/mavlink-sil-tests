"""Smoke-check a live ArduPilot/PX4 SITL instance over MAVLink v2."""

from __future__ import annotations

import argparse
import sys

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from mavlink_sil.sim import MODE_BY_ID


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Verify connectivity to real ArduPilot/PX4 SITL.")
    parser.add_argument(
        "--endpoint",
        default="udpin:0.0.0.0:14550",
        help="MAVLink endpoint (e.g. udpin:0.0.0.0:14550 or tcp:127.0.0.1:5760)",
    )
    parser.add_argument("--timeout", type=float, default=15.0, help="Seconds to wait for HEARTBEAT")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    print(f"Connecting to {args.endpoint} ...")
    conn = mavutil.mavlink_connection(args.endpoint, source_system=255, source_component=190)
    try:
        hb = conn.wait_heartbeat(timeout=args.timeout)
        if hb is None:
            print("Timed out waiting for HEARTBEAT.", file=sys.stderr)
            raise SystemExit(1)

        mode_name = MODE_BY_ID.get(int(hb.custom_mode), f"UNKNOWN({hb.custom_mode})")
        armed = bool(int(hb.base_mode) & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)
        print(
            f"HEARTBEAT OK | sysid={conn.target_system} compid={conn.target_component} "
            f"| mode={mode_name} | armed={armed}"
        )
    finally:
        conn.close()


if __name__ == "__main__":
    main()
