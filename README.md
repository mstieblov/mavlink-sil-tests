# mavlink-sil-tests

Headless MAVLink v2 Software-in-the-Loop (SIL) test suite using `pymavlink` and `pytest`.

Runs out of the box against a small built-in UDP MAVLink v2 vehicle simulator (`src/mavlink_sil/sim.py`) so it executes in ~3 seconds with no GPU or heavy C++ build. `MavlinkVehicleClient` speaks standard ArduCopter MAVLink v2 messages, so the same client can be pointed at a real ArduPilot/PX4 SITL instance (`udpin:127.0.0.1:14550`).

## Tests covered

- Heartbeat receipt and flight-mode switching (`STABILIZE`, `GUIDED`, `LOITER`, `RTL`) with `COMMAND_ACK`
- Arm, takeoff altitude climb, and disarm
- GCS link-loss timeout -> automatic `RTL` failsafe
- GPS loss (`fix_type=0`) -> blocks arming in `GUIDED` and switches to `LAND` when airborne
- Low battery (`<= 15%`) -> automatic `RTL` failsafe

## Run

```bash
uv sync --python 3.12 --extra dev
.venv/bin/pytest -v
```

## Real ArduPilot SITL (Docker)

On a machine with Docker installed:

```bash
docker compose -f docker-compose.sitl.yml up -d
.venv/bin/python scripts/check_real_sitl.py --endpoint udpin:0.0.0.0:14550
```

(Or connect over TCP with `--endpoint tcp:127.0.0.1:5760`.)
