"""Read-only VTX tool: identify the programmer, detect the VTX, back up its flash.

    uv run python -m hdzero_linux.vtx_backup info      # programmer only, sends nothing
    uv run python -m hdzero_linux.vtx_backup detect    # official VTX detection sequence
    uv run python -m hdzero_linux.vtx_backup backup    # detect, read the flash twice, save it

Add --dry-run to run against the simulator and print every packet instead.
"""

import argparse
import hashlib
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import TextIO

import usb.core

from hdzero_linux.ch341_protocol import (
    CMD_I2C_STREAM,
    CMD_SET_OUTPUT,
    CMD_SPI_STREAM,
    CS_ASSERT_D0,
    CS_ASSERT_PACKET,
    CS_RELEASE,
    chip_version_supported,
    decode_spi_response,
)
from hdzero_linux.ch341_usb import (
    ProgrammerError,
    ProgrammerInfo,
    Trace,
    find_programmer,
    open_link,
    read_info,
)
from hdzero_linux.simulator import SimulatedProgrammer, simulated_link
from hdzero_linux.vtx_flash import (
    FLASH_SIZE,
    MSB_FIRST,
    PAGE_SIZE,
    READ_ONLY_POLICY,
    TARGET_ID_ADDRESS,
    VTX_FLASH_CHIPS,
    Link,
    ProtocolError,
    UnsafeCommandError,
    detect_vtx,
    read_flash,
    recognized_vtx_chip,
)

BACKUP_DIR = Path("backups")
LOG_DIR = Path("logs")
ERASED = 0xFF
DRY_RUN_PACKETS_SHOWN = 40
SIMULATED_JEDEC_ID = 0xEF4014
SIMULATED_TARGET_ID = 0x5A
EACCES = 13
REPLUG_ADVICE = (
    "Before trying again, unplug the programmer's USB cable and plug it back in:"
    " that resets the CH341 and leaves the flash as it is."
)


def simulated_image() -> bytes:
    """Fake flash contents for --dry-run: 24 KiB "firmware", a target ID, rest erased."""
    image = bytearray((ERASED,)) * FLASH_SIZE
    image[:0x6000] = bytes(index & 0xFF for index in range(0x6000))
    image[TARGET_ID_ADDRESS] = SIMULATED_TARGET_ID
    return bytes(image)


def describe_packet(data: bytes) -> str:
    """Human-readable label for one bulk OUT packet."""
    if data == CS_RELEASE:
        label = "chip select release"
    elif data == CS_ASSERT_PACKET:
        padding = len(CS_ASSERT_PACKET) - len(CS_ASSERT_D0)
        return f"{'chip select (D0 low)':<32} {CS_ASSERT_D0.hex(' ').upper()} + {padding} zero bytes"
    elif data[0] == CMD_SET_OUTPUT:
        label = f"SetOutput data=0x{data[3]:02X}00"
    elif data[0] == CMD_I2C_STREAM:
        label = f"SetStream speed bits {data[1] & 0x0F}"
    elif data[0] == CMD_SPI_STREAM:
        clocked = decode_spi_response(data[1:], msb_first=MSB_FIRST)
        label = f"SPI {len(clocked)} B: {clocked[:6].hex(' ').upper()} ..."
        return f"{label:<32} {data[:8].hex(' ').upper()} ... (then read the answer)"
    else:
        label = "unknown"
    return f"{label:<32} {data.hex(' ').upper()}"


def print_info(info: ProgrammerInfo) -> None:
    supported = (
        "supported" if chip_version_supported(info.chip_version) else "NOT supported"
    )
    driver = "spi-ch341 bound" if info.kernel_driver_bound else "no kernel driver bound"
    print(f"Programmer: USB bus {info.bus} device {info.address}")
    print(f"CH341 chip version: 0x{info.chip_version:02X} ({supported})")
    print(f"Kernel: {driver}")


def print_detection(ids: tuple[int, ...]) -> int | None:
    for index, jedec_id in enumerate(ids):
        print(f"  switch {index}: JEDEC ID 0x{jedec_id:06X}")
    chip = recognized_vtx_chip(ids)
    if chip is None:
        print("VTX not detected (the official app would keep waiting).")
    else:
        print(f"VTX detected: flash 0x{chip:06X} ({VTX_FLASH_CHIPS[chip]})")
    return chip


def show_progress(address: int) -> None:
    done = address + PAGE_SIZE
    if done % (64 * 1024) == 0:
        print(
            f"\r  read {done // 1024:4d} / {FLASH_SIZE // 1024} KiB",
            end="",
            file=sys.stderr,
            flush=True,
        )
        if done == FLASH_SIZE:
            print(file=sys.stderr)


def summarize_image(image: bytes) -> None:
    firmware = image[:TARGET_ID_ADDRESS]
    firmware_end = len(firmware.rstrip(bytes((ERASED,))))
    tail = image[TARGET_ID_ADDRESS + 1 :]
    print(f"SHA-256: {hashlib.sha256(image).hexdigest()}")
    print(
        f"Firmware area 0x00000-0x0FFFF: data up to 0x{firmware_end:05X} ({firmware_end} bytes)"
    )
    print(
        f"Target ID byte at 0x{TARGET_ID_ADDRESS:05X}: 0x{image[TARGET_ID_ADDRESS]:02X}"
    )
    print(
        f"Non-erased bytes after 0x{TARGET_ID_ADDRESS:05X}: {sum(byte != ERASED for byte in tail)}"
    )


def save_backup(image: bytes, chip: int, label: str = "") -> Path:
    """Write image to backups/; never overwrites an existing file."""
    BACKUP_DIR.mkdir(exist_ok=True)
    suffix = f"-{label}" if label else ""
    path = BACKUP_DIR / f"vtx-{chip:06X}-{timestamp()}{suffix}.bin"
    with path.open("xb") as backup_file:
        backup_file.write(image)
    return path


def read_flash_twice(link: Link) -> bytes:
    """The whole flash, read twice; raises ProtocolError unless both reads agree."""
    print("Reading the flash, pass 1 of 2 ...")
    first = read_flash(link, show_progress)
    print("Reading the flash, pass 2 of 2 ...")
    second = read_flash(link, show_progress)
    if first != second:
        differing = sum(a != b for a, b in zip(first, second, strict=True))
        msg = f"the two reads differ in {differing} bytes; check the connection"
        raise ProtocolError(msg)
    print("Both reads are identical.")
    return first


def backup(link: Link, chip: int, *, dry_run: bool) -> int:
    first = read_flash_twice(link)
    summarize_image(first)
    if dry_run:
        print("Dry run: nothing saved.")
    else:
        print(f"Saved: {save_backup(first, chip)}")
    return 0


def run_on_link(link: Link, command: str, *, dry_run: bool) -> int:
    print("Detecting VTX with the official sequence ...")
    chip = print_detection(detect_vtx(link))
    if command == "detect":
        return 0
    if chip is None:
        print("No backup without a detected VTX.")
        return 1
    return backup(link, chip, dry_run=dry_run)


def run_dry(command: str) -> int:
    programmer = SimulatedProgrammer(
        jedec_id=SIMULATED_JEDEC_ID, memory=simulated_image()
    )
    print("DRY RUN: simulated programmer and W25Q80, no USB access.")
    status = (
        0
        if command == "info"
        else run_on_link(simulated_link(programmer), command, dry_run=True)
    )
    print(
        f"\nFirst {min(DRY_RUN_PACKETS_SHOWN, len(programmer.sent))} of"
        f" {len(programmer.sent)} packets that would be sent:"
    )
    for data in programmer.sent[:DRY_RUN_PACKETS_SHOWN]:
        print(f"  {describe_packet(data)}")
    return status


def find_supported_programmer() -> usb.core.Device | None:
    """The programmer, after printing its details; None if its chip is not covered."""
    device = find_programmer()
    info = read_info(device)
    print_info(info)
    if not chip_version_supported(info.chip_version):
        print("Stopping: this chip version is not covered by the verified protocol.")
        return None
    return device


def new_trace_path() -> Path:
    LOG_DIR.mkdir(exist_ok=True)
    path = LOG_DIR / f"usb-trace-{timestamp()}.log"
    print(f"USB trace: {path}")
    return path


def run_hardware(command: str) -> int:
    if command == "info":
        print_info(read_info(find_programmer()))
        return 0
    device = find_supported_programmer()
    if device is None:
        return 1
    with new_trace_path().open("a", encoding="utf-8") as trace_file:
        trace = make_trace(trace_file)
        link = open_link(device, trace, READ_ONLY_POLICY)
        try:
            return run_on_link(link, command, dry_run=False)
        finally:
            link.close()


def make_trace(trace_file: TextIO) -> Trace:
    """Timestamped, line-flushed log of every USB step, so a hang shows its last step."""
    start = time.monotonic()

    def trace(message: str) -> None:
        trace_file.write(f"{time.monotonic() - start:10.4f}  {message}\n")
        trace_file.flush()

    return trace


def timestamp() -> str:
    return datetime.now().astimezone().strftime("%Y%m%d-%H%M%S")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("command", choices=("info", "detect", "backup"))
    parser.add_argument(
        "--dry-run", action="store_true", help="use the simulator instead of USB"
    )
    arguments = parser.parse_args()
    try:
        if arguments.dry_run:
            return run_dry(arguments.command)
        return run_hardware(arguments.command)
    except usb.core.USBError as error:
        if error.errno == EACCES:
            print(
                "USB permission denied: install packaging/70-hdzero-programmer.rules (see README)."
            )
            return 1
        print(f"USB error: {error}")
        print_earlier_errors(error)
    except (ProgrammerError, ProtocolError, UnsafeCommandError) as error:
        print(f"Stopped: {error}")
        print_earlier_errors(error)
    if not arguments.dry_run and arguments.command != "info":
        print(REPLUG_ADVICE)
    return 1


def print_earlier_errors(error: BaseException) -> None:
    """A failed cleanup can hide the error that caused it; show the whole chain."""
    earlier = error.__context__
    while earlier is not None:
        print(f"  after: {earlier}")
        earlier = earlier.__context__


if __name__ == "__main__":
    raise SystemExit(main())
