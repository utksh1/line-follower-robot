import os
import signal
import subprocess
import sys
from pathlib import Path

DEVICE_UUID = "9A0B17D0-2245-DB4D-0D0E-A145A4CB8F4B"
PORT = Path("/tmp/cu.c3-ble")

NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_WRITE = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_NOTIFY = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


def main():
    if PORT.is_symlink():
        if PORT.exists():
            print(f"{PORT} is already active. Stop the other bridge first.")
            return
        PORT.unlink()
    elif PORT.exists():
        print(f"{PORT} already exists and is not a symlink.")
        return

    command = [
        sys.executable,
        "-m",
        "ble_serial",
        "-d",
        DEVICE_UUID,
        "-s",
        NUS_SERVICE,
        "-r",
        NUS_NOTIFY,
        "-w",
        NUS_WRITE,
        "-t",
        "15",
        "-p",
        str(PORT),
    ]

    print("Connecting directly to ESP32...")
    print(f"Bluetooth UUID: {DEVICE_UUID}")
    print(f"Waiting for virtual port: {PORT}")

    process = subprocess.Popen(command)

    try:
        process.wait()
    except KeyboardInterrupt:
        print("\nStopping BLE bridge...")
        process.send_signal(signal.SIGINT)
        process.wait()
    finally:
        if PORT.is_symlink():
            PORT.unlink()


if __name__ == "__main__":
    main()
