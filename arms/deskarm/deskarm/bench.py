"""One isolated BusLinker servo, read-only. There is no motion or configuration API."""

from __future__ import annotations

import json
import struct
import time
from argparse import ArgumentParser

# Hiwonder Bus Servo Communication Protocol, tables 1 and 4.
# Only non-broadcast temperature, input voltage and raw position reads.
READS = {26: ("temperature_c", "<B"), 27: ("supply_mv", "<H"), 28: ("position_ticks", "<h")}
SYNC = b"\x55\x55"


def request(address, op):
    if type(address) is not int or not 0 <= address <= 253:
        raise ValueError("choose one known ID in 0..253")
    if type(op) is not int or op not in READS:
        raise ValueError("only direct telemetry queries are supported")
    packet = bytes((address, 3, op))
    return SYNC + packet + bytes((~sum(packet) & 255,))


def decode(data, address, op):
    """Find an exact reply. Ignore USB echo, noise, unsolicited data and partial frames."""
    request(address, op)
    fmt = READS[op][1]
    size = struct.calcsize(fmt)
    start = SYNC + bytes((address, 3 + size, op))
    i = 0
    while (pos := data.find(start, i)) != -1:
        frame = data[pos : pos + size + 6]
        if len(frame) < size + 6:
            break
        if sum(frame[2:]) & 255 == 255:
            return struct.unpack_from(fmt, frame, 5)[0]
        i = pos + 1
    return None


def read_one(port, address):
    result = {"id": address}
    for op, (name, _) in READS.items():
        frame = request(address, op)
        port.reset_input_buffer()
        if port.write(frame) != len(frame):
            raise OSError("incomplete telemetry query")
        chunk = bytearray()
        until = time.monotonic() + 0.25
        while time.monotonic() < until and len(chunk) < 256:
            chunk.extend(port.read(1))
            value = decode(chunk, address, op)
            if value is not None:
                result[name] = value
                break
        else:
            raise TimeoutError(
                f"no valid {name} from ID {address}, check model, wiring, ID and jumpers"
            )
    return result


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True, help="local serial device, e.g. /dev/cu.usbserial-...")
    p.add_argument("--id", type=int, required=True, help="known servo ID, no scan")
    p.add_argument(
        "--one-unloaded-servo",
        action="store_true",
        required=True,
        help="confirm exactly one supported, unloaded servo with no arm attached",
    )
    args = p.parse_args()
    try:
        request(args.id, 26)
        import serial

        with serial.Serial(args.port, 115200, timeout=0.02, write_timeout=0.15) as port:
            print(json.dumps(read_one(port, args.id), indent=2))
    except (ValueError, OSError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
