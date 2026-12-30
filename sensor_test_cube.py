import json
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

mavlink = mavutil.mavlink
HERE = os.path.dirname(os.path.abspath(__file__))
WATER_DENSITY = 997          # kg/m3, use about 1025 for salt water
MESSAGES = ["SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3", "VFR_HUD", "AHRS2",
            "GLOBAL_POSITION_INT", "SCALED_IMU", "SCALED_IMU2", "SCALED_IMU3"]
PARAM_PREFIXES = ("BARO", "GND_", "EK3_SRC1_POSZ", "AHRS_EKF_TYPE", "TEMP")


def connection_address():
    if len(sys.argv) > 1:
        return sys.argv[1]
    with open(os.path.join(HERE, "app_settings.json"), encoding="utf-8") as f:
        return json.load(f)["cube"]["connection"]


def wait_for_autopilot(master):
    print("Waiting for the Cube ...")
    end = time.monotonic() + 15
    while time.monotonic() < end:
        m = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if m and m.type != mavlink.MAV_TYPE_GCS and m.autopilot != mavlink.MAV_AUTOPILOT_INVALID:
            return m.get_srcSystem(), m.get_srcComponent()
    sys.exit("No Cube heartbeat. Check the connection address.")


def heartbeat(master):
    master.mav.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def read_params(master, ap):
    print("Reading parameters (can take a minute) ...")
    master.mav.param_request_list_send(*ap)
    params, seen, total = {}, set(), None
    quiet, last_beat = time.monotonic(), 0.0
    while time.monotonic() - quiet < 4:
        if time.monotonic() - last_beat > 1:
            heartbeat(master)
            last_beat = time.monotonic()
        m = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if m is None or (m.get_srcSystem(), m.get_srcComponent()) != ap:
            continue
        quiet, total = time.monotonic(), m.param_count
        seen.add(m.param_index)
        if m.param_id.startswith(PARAM_PREFIXES):
            params[m.param_id] = m.param_value
        if len(seen) >= total:
            break
    if total is None or len(seen) < total:
        print(f"WARNING: got {len(seen)} of {total} parameters, the list below may be incomplete")
    return params


def describe_devid(value):
    v = int(value)
    if v == 0:
        return "no sensor"
    bus_type = {1: "I2C", 2: "SPI", 3: "CAN"}.get(v & 0x7, "other")
    text = f"{bus_type} bus {(v >> 3) & 0x1F}, address 0x{(v >> 8) & 0xFF:02X}"
    if bus_type == "I2C":
        text += "   <-- on I2C: likely your external sensor"
    return text


def request_messages(master, ap):
    for name in MESSAGES:
        msg_id = getattr(mavlink, "MAVLINK_MSG_ID_" + name, None)
        if msg_id is not None:
            master.mav.command_long_send(*ap, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, 200000, 0, 0, 0, 0, 0)      # 5 Hz


def values_from(msg):
    """[(source name, value, unit)] for one message."""
    kind = msg.get_type()
    if kind.startswith("SCALED_PRESSURE"):
        return [(f"{kind}.press_abs", msg.press_abs, "hPa"), (f"{kind}.temperature", msg.temperature / 100, "C")]
    if kind == "VFR_HUD":
        return [("VFR_HUD.alt (depth)", -msg.alt, "m")]
    if kind == "AHRS2":
        return [("AHRS2.altitude (depth)", -msg.altitude, "m")]
    if kind == "GLOBAL_POSITION_INT":
        return [("GLOBAL_POSITION_INT.rel_alt (depth)", -msg.relative_alt / 1000, "m")]
    if kind.startswith("SCALED_IMU") and getattr(msg, "temperature", 0):
        return [(f"{kind}.temperature", msg.temperature / 100, "C")]
    return []


def main():
    address = connection_address()
    master = mavutil.mavlink_connection(address, baud=115200)
    ap = wait_for_autopilot(master)
    params = read_params(master, ap)

    lines = ["PARAMETERS"]
    for name in sorted(params):
        extra = describe_devid(params[name]) if "DEVID" in name or "DEV_ID" in name else ""
        lines.append(f"  {name:<22} {params[name]:<12g} {extra}")

    request_messages(master, ap)
    latest, first = {}, {}           # name -> (value, unit, time), name -> first value
    start = time.monotonic()
    last_beat = last_draw = 0.0
    os.system("")                    # enables cursor codes on Windows
    print("\n".join(lines), flush=True)     # parameters are printed once
    print()
    drawn = 0                        # lines of the live table now on screen
    try:
        while True:
            now = time.monotonic()
            if now - last_beat > 1:
                heartbeat(master)
                last_beat = now
            msg = master.recv_match(blocking=True, timeout=0.2)
            if msg and (msg.get_srcSystem(), msg.get_srcComponent()) == ap:
                for name, value, unit in values_from(msg):
                    latest[name] = (value, unit, now)
                    first.setdefault(name, value)
            if now - last_draw < 0.5:
                continue
            last_draw = now
            table = [f"LIVE VALUES  {now - start:5.0f} s      (change = since start, Ctrl+C to stop)",
                     f"{'source':<40}{'value':>10} {'unit':<4}{'change':>9}  water"]
            for name, (value, unit, seen) in sorted(latest.items()):
                water = ""
                if unit == "hPa":
                    water = f"{(value - first[name]) * 100 / (WATER_DENSITY * 9.80665):+.2f}m"
                stale = " STALE" if now - seen > 2 else ""
                table.append(f"{name[:40]:<40}{value:10.2f} {unit:<4}{value - first[name]:+9.2f}  {water}{stale}")
            for name in ("SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3"):
                if f"{name}.press_abs" not in latest:
                    table.append(f"{name:<40}{'not received':>14}")
            up = f"\033[{drawn}F" if drawn else ""        # jump back to the top of the table
            sys.stdout.write(up + "".join(f"\033[2K{row}\n" for row in table) + "\033[J")
            sys.stdout.flush()
            drawn = len(table)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()