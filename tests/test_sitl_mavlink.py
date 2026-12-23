"""Headless SIL pytest suite verifying MAVLink v2 flight modes and failsafes."""

from __future__ import annotations

import time

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from mavlink_sil.client import MavlinkVehicleClient
from mavlink_sil.sim import MavlinkSimVehicle


@pytest.fixture()
def sitl_env():
    """Spin up an isolated headless MAVLink v2 vehicle + GCS client over UDP."""
    sim = MavlinkSimVehicle(listen_port=14560, target_port=14561, gcs_timeout_sec=0.45)
    sim.start()
    client = MavlinkVehicleClient(
        listen_endpoint="udpin:127.0.0.1:14561",
        target_endpoint="udpout:127.0.0.1:14560",
    )
    try:
        # Confirm link is alive
        client.wait_for("HEARTBEAT", timeout=2.0)
        yield sim, client
    finally:
        client.close()
        sim.stop()


def test_heartbeat_and_mode_switching(sitl_env: tuple[MavlinkSimVehicle, MavlinkVehicleClient]) -> None:
    _, client = sitl_env
    mode, armed = client.current_state()
    assert mode == "STABILIZE"
    assert armed is False

    for target in ("GUIDED", "LOITER", "RTL", "STABILIZE"):
        ack = client.set_mode(target)
        assert ack == mavlink2.MAV_RESULT_ACCEPTED
        assert client.wait_until(lambda t=target: client.current_state()[0] == t, timeout=1.5)


def test_arm_takeoff_and_disarm(sitl_env: tuple[MavlinkSimVehicle, MavlinkVehicleClient]) -> None:
    _, client = sitl_env
    client.send_gcs_heartbeat()
    assert client.set_mode("GUIDED") == mavlink2.MAV_RESULT_ACCEPTED
    assert client.arm(True) == mavlink2.MAV_RESULT_ACCEPTED
    assert client.takeoff(5.0) == mavlink2.MAV_RESULT_ACCEPTED

    reached = client.wait_until(
        lambda: client.altitude_m() >= 3.0, timeout=2.5, keep_heartbeat=True
    )
    assert reached is True

    assert client.arm(False) == mavlink2.MAV_RESULT_ACCEPTED
    assert client.wait_until(lambda: not client.current_state()[1], timeout=1.5)


def test_link_loss_triggers_rtl_failsafe(
    sitl_env: tuple[MavlinkSimVehicle, MavlinkVehicleClient]
) -> None:
    _, client = sitl_env
    client.send_gcs_heartbeat()
    assert client.set_mode("GUIDED") == mavlink2.MAV_RESULT_ACCEPTED
    assert client.arm(True) == mavlink2.MAV_RESULT_ACCEPTED

    # Stop sending GCS heartbeats and wait past gcs_timeout_sec (0.45s)
    time.sleep(0.75)
    assert client.wait_until(lambda: client.current_state()[0] == "RTL", timeout=1.5)


def test_gps_loss_blocks_arm_and_triggers_land_airborne(
    sitl_env: tuple[MavlinkSimVehicle, MavlinkVehicleClient]
) -> None:
    sim, client = sitl_env
    client.send_gcs_heartbeat()

    # Ground: GPS lost -> arming in GUIDED must be DENIED
    sim.set_gps_fix(0)
    assert client.set_mode("GUIDED") == mavlink2.MAV_RESULT_ACCEPTED
    assert client.arm(True) == mavlink2.MAV_RESULT_DENIED

    # Recover GPS, arm & climb, then drop GPS -> must switch to LAND
    sim.set_gps_fix(3)
    assert client.arm(True) == mavlink2.MAV_RESULT_ACCEPTED
    assert client.takeoff(4.0) == mavlink2.MAV_RESULT_ACCEPTED
    assert client.wait_until(lambda: client.altitude_m() >= 1.5, timeout=2.0, keep_heartbeat=True)

    sim.set_gps_fix(0)
    assert client.wait_until(lambda: client.current_state()[0] == "LAND", timeout=1.5, keep_heartbeat=True)


def test_low_battery_triggers_rtl_failsafe(
    sitl_env: tuple[MavlinkSimVehicle, MavlinkVehicleClient]
) -> None:
    sim, client = sitl_env
    client.send_gcs_heartbeat()
    assert client.set_mode("GUIDED") == mavlink2.MAV_RESULT_ACCEPTED
    assert client.arm(True) == mavlink2.MAV_RESULT_ACCEPTED

    sim.set_battery(10)
    assert client.wait_until(lambda: client.current_state()[0] == "RTL", timeout=1.5, keep_heartbeat=True)
