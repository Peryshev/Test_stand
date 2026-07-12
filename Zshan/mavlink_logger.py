"""
MAVLink Battery Telemetry Logger
cla/--------------------------------
Logs battery data (voltage, current, power, remaining %) coming from a
Pixhawk (PM08 power module) over a MAVLink serial link (RadioMaster TX
telemetry passthrough / RC receiver backpack) into a timestamped CSV file.

Usage:
    python mavlink_logger.py --port COM5 --baud 57600
    python mavlink_logger.py --list-ports
"""

import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

from pymavlink import mavutil
from serial.tools import list_ports

LOG_DIR = Path(__file__).parent / "logs"


def list_serial_ports():
    ports = list_ports.comports()
    if not ports:
        print("No serial ports found.")
        return
    for p in ports:
        print(f"  {p.device:8s}  {p.description}")


def main():
    parser = argparse.ArgumentParser(description="MAVLink battery telemetry CSV logger")
    parser.add_argument("--port", help="Serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=57600, help="Baud rate (default 57600)")
    parser.add_argument("--list-ports", action="store_true", help="List available serial ports and exit")
    args = parser.parse_args()

    if args.list_ports:
        list_serial_ports()
        return

    if not args.port:
        parser.error("--port is required (use --list-ports to see available ports)")

    LOG_DIR.mkdir(exist_ok=True)
    csv_path = LOG_DIR / f"battery_log_{datetime.now():%Y%m%d_%H%M%S}.csv"

    print(f"Connecting to {args.port} @ {args.baud} baud ...")
    master = mavutil.mavlink_connection(args.port, baud=args.baud)

    print("Waiting for heartbeat ...")
    master.wait_heartbeat()
    print(f"Heartbeat from system {master.target_system}, component {master.target_component}")

    # Ask the autopilot to stream battery/status data at 2 Hz
    master.mav.request_data_stream_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2, 1)

    print(f"Logging to {csv_path}  (Ctrl+C to stop)")
    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "timestamp", "msg_type",
            "voltage_V", "current_A", "power_W",
            "battery_remaining_pct", "consumed_mAh",
        ])
        f.flush()

        count = 0
        try:
            while True:
                msg = master.recv_match(
                    type=["BATTERY_STATUS", "SYS_STATUS"], blocking=True, timeout=5)
                if msg is None:
                    print("No telemetry for 5 s ... still waiting")
                    continue

                ts = datetime.now().isoformat(timespec="milliseconds")

                if msg.get_type() == "BATTERY_STATUS":
                    voltage = msg.voltages[0] / 1000.0 if msg.voltages[0] != 65535 else None
                    current = msg.current_battery / 100.0 if msg.current_battery != -1 else None
                    consumed = msg.current_consumed if msg.current_consumed != -1 else None
                    remaining = msg.battery_remaining if msg.battery_remaining != -1 else None
                else:  # SYS_STATUS
                    voltage = msg.voltage_battery / 1000.0 if msg.voltage_battery != 65535 else None
                    current = msg.current_battery / 100.0 if msg.current_battery != -1 else None
                    consumed = None
                    remaining = msg.battery_remaining if msg.battery_remaining != -1 else None

                power = round(voltage * current, 2) if voltage is not None and current is not None else None

                writer.writerow([ts, msg.get_type(), voltage, current, power, remaining, consumed])
                f.flush()

                count += 1
                if count % 10 == 0:
                    print(f"[{ts}] V={voltage} V  I={current} A  P={power} W  rem={remaining}%")
        except KeyboardInterrupt:
            print(f"\nStopped. {count} rows written to {csv_path}")


if __name__ == "__main__":
    main()
