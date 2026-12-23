import asyncio
from bleak import BleakScanner


async def main():
    print("Scanning for Bluetooth devices for 10 seconds...\n")

    devices = await BleakScanner.discover(
        timeout=10,
        return_adv=True
    )

    found = False

    for address, (device, advertisement) in devices.items():
        name = advertisement.local_name or device.name or "(unnamed)"

        if name.upper().startswith("C3-"):
            print(f"ESP32 found: {name}")
            print(f"Bluetooth address: {address}")
            found = True

    if not found:
        print("No C3- device found.")
        print("Make sure the ESP32 is powered and not connected elsewhere.")


if __name__ == "__main__":
    asyncio.run(main())
