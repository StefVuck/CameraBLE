#!/usr/bin/env python3
"""
receive_frames.py – BLE JPEG frame receiver for ESP32-P4-NANO camera stream.

Connects to the ESP32-CAM BLE peripheral, reassembles chunked JPEG frames
from notifications, and saves / displays each frame as it arrives.

Requirements:
    pip install bleak pillow

Usage:
    python receive_frames.py [--save-dir ./frames] [--show] [--device <name_or_addr>]
"""

import argparse
import asyncio
import os
import struct
import time
from collections import defaultdict
from pathlib import Path

from bleak import BleakClient, BleakScanner

# ── UUIDs (must match ble_server.c) ─────────────────────────────────────────
# These are the 128-bit UUIDs encoded as standard UUID strings.
# The bytes in ble_server.c are little-endian, so reorder for string form:
#   fb349b5f-8000-0080-0010-000000000001  (service)
#   fb349b5f-8000-0080-0010-000000000002  (JPEG characteristic)
SVC_UUID  = "fb349b5f-8000-0080-0010-000000000001"
JPEG_UUID = "fb349b5f-8000-0080-0010-000000000002"

DEVICE_NAME = "ESP32-CAM"
CHUNK_HDR_LEN = 6   # frame_id(2) + chunk_idx(2) + total_chunks(2)


class FrameAssembler:
    """Reassembles JPEG frames from BLE notification chunks."""

    def __init__(self, on_frame):
        """
        on_frame: async callable(frame_id, jpeg_bytes) called for each complete frame.
        """
        self._on_frame   = on_frame
        # {frame_id: {chunk_idx: bytes}}
        self._chunks     = defaultdict(dict)
        # {frame_id: int}
        self._totals     = {}
        self._last_frame = None

    def feed(self, data: bytes):
        if len(data) < CHUNK_HDR_LEN:
            print(f"[WARN] notification too short ({len(data)} bytes), ignored")
            return None

        frame_id, chunk_idx, total_chunks = struct.unpack_from("<HHH", data, 0)
        payload = data[CHUNK_HDR_LEN:]

        self._chunks[frame_id][chunk_idx] = payload
        self._totals[frame_id] = total_chunks

        if len(self._chunks[frame_id]) == total_chunks:
            # All chunks received – reassemble in order.
            jpeg = b"".join(
                self._chunks[frame_id][i] for i in range(total_chunks)
            )
            # Clean up state for this frame.
            del self._chunks[frame_id]
            del self._totals[frame_id]
            return frame_id, jpeg

        return None


async def run(device_name: str, save_dir: Path | None, show: bool):
    print(f"Scanning for '{device_name}'...")

    device = await BleakScanner.find_device_by_name(device_name, timeout=15.0)
    if device is None:
        raise RuntimeError(
            f"Could not find '{device_name}'. "
            "Make sure the ESP32 is powered and advertising."
        )
    print(f"Found: {device.name}  [{device.address}]")

    frame_count = 0
    total_bytes = 0
    t_start     = time.monotonic()

    if save_dir:
        save_dir.mkdir(parents=True, exist_ok=True)

    # PIL is optional – only needed for --show
    Image = None
    if show:
        try:
            from PIL import Image as _Image
            Image = _Image
        except ImportError:
            print("[WARN] Pillow not installed, --show ignored. "
                  "Install with: pip install pillow")
            show = False

    async def on_frame(frame_id: int, jpeg: bytes):
        nonlocal frame_count, total_bytes
        frame_count += 1
        total_bytes += len(jpeg)
        elapsed = time.monotonic() - t_start
        fps = frame_count / elapsed if elapsed > 0 else 0

        print(f"Frame {frame_id:5d} | {len(jpeg):6d} bytes | "
              f"total {frame_count} frames | {fps:.2f} fps")

        # Validate basic JPEG structure.
        if not (jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"):
            print("[WARN] Received data does not look like a valid JPEG")

        if save_dir:
            path = save_dir / f"frame_{frame_id:05d}.jpg"
            path.write_bytes(jpeg)
            print(f"       Saved → {path}")

        if show and Image:
            import io
            try:
                img = Image.open(io.BytesIO(jpeg))
                img.show()
            except Exception as e:
                print(f"[WARN] Could not display frame: {e}")

    assembler = FrameAssembler(on_frame)

    def notification_handler(sender, data: bytearray):
        result = assembler.feed(bytes(data))
        if result is not None:
            fid, jpeg = result
            asyncio.get_event_loop().create_task(on_frame(fid, jpeg))

    print(f"Connecting to {device.address}...")
    async with BleakClient(device, timeout=20.0) as client:
        print(f"Connected (MTU={client.mtu_size})")

        # Subscribe to JPEG characteristic notifications.
        await client.start_notify(JPEG_UUID, notification_handler)
        print("Subscribed to JPEG notifications. Waiting for frames...")
        print("Press Ctrl-C to stop.\n")

        try:
            while True:
                await asyncio.sleep(1)
        except asyncio.CancelledError:
            pass
        finally:
            await client.stop_notify(JPEG_UUID)

    elapsed = time.monotonic() - t_start
    print(f"\nDone. {frame_count} frames, {total_bytes/1024:.1f} KB total, "
          f"{elapsed:.1f} s elapsed, "
          f"{frame_count/elapsed:.2f} fps average.")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device",   default=DEVICE_NAME,
                        help=f"BLE device name or address (default: {DEVICE_NAME})")
    parser.add_argument("--save-dir", default="./frames", type=Path,
                        help="Directory to save JPEG frames (default: ./frames). "
                             "Pass empty string to disable saving.")
    parser.add_argument("--show",     action="store_true",
                        help="Open each frame in the system image viewer")
    args = parser.parse_args()

    save_dir = args.save_dir if str(args.save_dir) else None

    try:
        asyncio.run(run(args.device, save_dir, args.show))
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except RuntimeError as e:
        print(f"Error: {e}")
        raise SystemExit(1)


if __name__ == "__main__":
    main()
