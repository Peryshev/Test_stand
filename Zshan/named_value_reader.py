"""
Step 1: NAMED_VALUE_FLOAT reader
--------------------------------
Reads a MAVLink stream from a USB serial port at 115200 baud and prints
only NAMED_VALUE_FLOAT (msg id 251) values for these names:
    ST_Volt, ST_Amp, ST_Watt, ST_WTarg, ST_PWM   (15 Hz stream)

Usage:
    python named_value_reader.py            # prompts for COM port
    python named_value_reader.py COM5       # port as argument
"""

import sys
import time

from pymavlink import mavutil
from serial.tools import list_ports

BAUD = 115200
WANTED = ["ST_Volt", "ST_Amp", "ST_Watt", "ST_WTarg", "ST_PWM"]


def pick_port() -> str:
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = list_ports.comports()
    if ports:
        print("Available serial ports:")
        for p in ports:
            print(f"  {p.device:8s}  {p.description}")
    return input("Enter COM port (e.g. COM5): ").strip()


def open_connection(port: str):
    # Serial port needs a baud rate; UDP/TCP strings (used for testing) don't.
    if port.upper().startswith("COM") or port.startswith("/dev/"):
        return mavutil.mavlink_connection(port, baud=BAUD)
    return mavutil.mavlink_connection(port)


def connect(port: str):
    """Open the MAVLink connection, retrying until it succeeds."""
    while True:
        try:
            master = open_connection(port)
            print(f"Connected to {port} @ {BAUD}")
            return master
        except Exception as e:
            print(f"Connection failed ({e}), retrying in 2 s ...")
            time.sleep(2)


def main():
    port = pick_port()
    master = connect(port)

    values = {name: None for name in WANTED}

    while True:
        try:
            msg = master.recv_match(type="NAMED_VALUE_FLOAT", blocking=True, timeout=3)
        except Exception as e:
            # Serial dropout / corrupted stream — reconnect
            print(f"\nRead error ({e}), reconnecting ...")
            try:
                master.close()
            except Exception:
                pass
            master = connect(port)
            continue

        if msg is None:
            print("No NAMED_VALUE_FLOAT for 3 s ... waiting")
            continue

        # name field arrives as bytes or str, possibly null-padded
        name = msg.name
        if isinstance(name, bytes):
            name = name.decode("ascii", errors="ignore")
        name = name.rstrip("\x00").strip()

        if name not in values:
            continue  # not one of our 5 variables

        values[name] = msg.value

        line = " | ".join(
            f"{n}: {v:8.2f}" if v is not None else f"{n}: {'--':>8s}"
            for n, v in values.items()
        )
        print(f"\r{line}", end="", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
