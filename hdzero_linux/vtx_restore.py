"""Write a flash backup back to the VTX with the official update sequence.

    uv run python -m hdzero_linux.vtx_restore BACKUP.bin --dry-run
    uv run python -m hdzero_linux.vtx_restore BACKUP.bin

Before anything is written, over a read-only link: detect the VTX, read the
whole flash twice and save it as a new backup, and check that everything the
update does not touch (0x011000 onwards) matches BACKUP.bin, so a backup of
another VTX is refused. Then it asks for confirmation and opens a second link
whose guard allows the official update frames: detect again, check the status
register, erase and program as the official app does (see vtx_program), and
read the whole flash back to compare it with what it must hold.
"""

import argparse
import sys
from collections import Counter
from collections.abc import Callable
from pathlib import Path

import usb.core

from hdzero_linux.ch341_usb import ProgrammerError, open_link
from hdzero_linux.simulator import SimulatedProgrammer, frames_sent, simulated_link
from hdzero_linux.vtx_backup import (
    EACCES,
    REPLUG_ADVICE,
    find_supported_programmer,
    make_trace,
    new_trace_path,
    print_detection,
    print_earlier_errors,
    read_flash_twice,
    save_backup,
    show_progress,
)
from hdzero_linux.vtx_flash import (
    JEDEC_ID_FRAME,
    OPCODE_READ_DATA,
    READ_ONLY_POLICY,
    FramePolicy,
    Link,
    ProtocolError,
    UnsafeCommandError,
    detect_vtx,
    read_flash,
)
from hdzero_linux.vtx_program import (
    ERASE_FIRMWARE_FRAME,
    ERASE_TARGET_ID_FRAME,
    OPCODE_PAGE_PROGRAM,
    READ_STATUS_FRAME,
    TARGET_ID_SECTOR_END,
    VTX_WRITE_POLICY,
    WRITE_DISABLE_FRAME,
    WRITE_ENABLE_FRAME,
    FirmwareImage,
    FlashNotReadyError,
    VerifyError,
    check_ready,
    image_from_backup,
    write_vtx,
)

type OpenLink = Callable[[FramePolicy], Link]

CONFIRMATION_WORD = "write"
DRY_RUN_FRAMES_SHOWN = 30
SIMULATED_JEDEC_ID = 0xEF4014
INCOMPLETE_WARNING = (
    "\nTHE VTX FLASH MAY BE INCOMPLETE: do not use the VTX until a write has finished"
    "\nand verified. The backup file is untouched. Unplug and replug the programmer,"
    "\nthen run the same command again."
)


class RestoreRefusedError(RuntimeError):
    """A check before writing failed; nothing was written."""


def describe_image(image: FirmwareImage) -> None:
    target = (
        "left erased (0xFF)" if image.target_id is None else f"0x{image.target_id:02X}"
    )
    print(
        f"Firmware: {len(image.firmware)} bytes, {len(image.pages())} pages from 0x000000"
    )
    print(f"Target ID at 0x010000: {target}")


def detect_chip(link: Link) -> int:
    print("Detecting VTX with the official sequence ...")
    chip = print_detection(detect_vtx(link))
    if chip is None:
        msg = "no VTX detected"
        raise RestoreRefusedError(msg)
    return chip


def check_backup_matches(before: bytes, backup: bytes) -> None:
    """Everything the update leaves alone must already equal the backup."""
    untouched_before = before[TARGET_ID_SECTOR_END:]
    untouched_backup = backup[TARGET_ID_SECTOR_END:]
    if untouched_before != untouched_backup:
        differing = sum(
            a != b for a, b in zip(untouched_before, untouched_backup, strict=True)
        )
        msg = (
            f"the flash differs from the backup in {differing} bytes from"
            f" 0x{TARGET_ID_SECTOR_END:06X} on, which the update does not touch;"
            " this backup is probably from another VTX"
        )
        raise RestoreRefusedError(msg)


def show_write_progress(total_pages: int) -> Callable[[int], None]:
    def progress(address: int) -> None:
        done = address // 256 + 1
        print(
            f"\r  programmed {done:3d} / {total_pages} pages",
            end="",
            file=sys.stderr,
            flush=True,
        )
        if done == total_pages:
            print(file=sys.stderr)

    return progress


def read_before_writing(
    open_link_with: OpenLink, save: Callable[[bytes, int], Path | None]
) -> tuple[int, bytes]:
    """Over a read-only link: detect, read the flash twice, save it. (chip, flash)."""
    link = open_link_with(READ_ONLY_POLICY)
    try:
        chip = detect_chip(link)
        before = read_flash_twice(link)
    finally:
        link.close()
    saved = save(before, chip)
    if saved is not None:
        print(f"Flash before writing saved: {saved}")
    return chip, before


def program_and_verify(link: Link, image: FirmwareImage, expected: bytes) -> bytes:
    """The update itself, then one more full read compared with expected."""
    write_vtx(link, image, show_write_progress(len(image.pages())))
    print("Reading the whole flash back ...")
    after = read_flash(link, show_progress)
    if after != expected:
        differing = sum(a != b for a, b in zip(after, expected, strict=True))
        msg = f"the flash differs from what it must hold in {differing} bytes"
        raise VerifyError(msg)
    print("Done: every page verified and the whole flash matches what it must hold.")
    return after


def check_same_flash(link: Link, before: bytes) -> None:
    """Re-read everything over the write link; it must still equal the saved copy.

    Catches a VTX swapped (or changed) while the confirmation was pending: the
    saved copy would not be its contents, and the update would destroy them.
    """
    print("Reading the whole flash again, to be sure it is still the one saved ...")
    now = read_flash(link, show_progress)
    if now != before:
        differing = sum(a != b for a, b in zip(now, before, strict=True))
        msg = (
            f"the flash differs from the copy saved before confirmation in {differing}"
            " bytes; was the VTX changed?"
        )
        raise RestoreRefusedError(msg)


def write_and_verify(
    open_link_with: OpenLink,
    chip: int,
    image: FirmwareImage,
    before_and_expected: tuple[bytes, bytes],
) -> bytes:
    """Over a write link: detect, re-read, check status, update, read back."""
    before, expected = before_and_expected
    link = open_link_with(VTX_WRITE_POLICY)
    try:
        if detect_chip(link) != chip:
            msg = "a different flash chip answered than during the backup"
            raise RestoreRefusedError(msg)
        check_same_flash(link, before)
        status = check_ready(link)
        print(f"Status register 0x{status:02X}: not busy, not protected.")
        print("Erasing and programming with the official VTX update sequence ...")
        try:
            after = program_and_verify(link, image, expected)
        except BaseException:
            # Also on Ctrl+C: once erasing has begun, the user must know.
            print(INCOMPLETE_WARNING)
            raise
    finally:
        link.close()
    return after


def restore(
    open_link_with: OpenLink,
    backup: bytes,
    *,
    confirm: Callable[[], bool],
    save: Callable[[bytes, int], Path | None],
) -> int:
    try:
        image = image_from_backup(backup)
    except ValueError as error:
        raise RestoreRefusedError(str(error)) from error
    describe_image(image)
    chip, before = read_before_writing(open_link_with, save)
    check_backup_matches(before, backup)
    expected = image.expected_flash(before)
    changing = sum(a != b for a, b in zip(before, expected, strict=True))
    if changing:
        print(
            f"{changing} bytes in 0x000000-0x{TARGET_ID_SECTOR_END - 1:06X} will change."
        )
    else:
        print(
            "The flash already holds this backup: writing it exercises the write path"
            " and leaves the same bytes."
        )
    if not confirm():
        print("Nothing written.")
        return 1
    after = write_and_verify(open_link_with, chip, image, (before, expected))
    if after == backup:
        print("The flash now equals the backup file byte for byte.")
    return 0


def confirm_on_terminal(*, assume_yes: bool) -> Callable[[], bool]:
    def confirm() -> bool:
        if assume_yes:
            print("Confirmed with --yes.")
            return True
        try:
            answer = input(
                f'Type "{CONFIRMATION_WORD}" to erase and program the VTX flash: '
            )
        except EOFError:
            return False
        return answer.strip() == CONFIRMATION_WORD

    return confirm


def describe_frame(frame: bytes) -> str:
    fixed = {
        JEDEC_ID_FRAME: "read JEDEC ID",
        READ_STATUS_FRAME: "read status",
        WRITE_ENABLE_FRAME: "write enable",
        WRITE_DISABLE_FRAME: "write disable",
        ERASE_FIRMWARE_FRAME: "erase 64 KiB block at 0x000000",
        ERASE_TARGET_ID_FRAME: "erase 4 KiB sector at 0x010000",
    }
    if frame in fixed:
        return fixed[frame]
    address = int.from_bytes(frame[1:4], "big")
    if frame[0] == OPCODE_READ_DATA:
        return f"read page 0x{address:06X}"
    if frame[0] == OPCODE_PAGE_PROGRAM:
        return f"program 0x{address:06X}, {len(frame) - 4} bytes"
    return f"UNKNOWN {frame[:8].hex(' ')}"


def print_frames(frames: list[bytes]) -> None:
    """Consecutive identical labels collapsed, the first DRY_RUN_FRAMES_SHOWN lines."""
    lines: list[tuple[str, int]] = []
    for frame in frames:
        label = describe_frame(frame)
        if lines and lines[-1][0] == label:
            lines[-1] = (label, lines[-1][1] + 1)
        else:
            lines.append((label, 1))
    for label, count in lines[:DRY_RUN_FRAMES_SHOWN]:
        print(f"  {label}" + (f"  x{count}" if count > 1 else ""))
    print(f"  ... {len(lines)} lines in all")
    totals = Counter(
        describe_frame(frame).split(" 0x")[0].removesuffix(" at") for frame in frames
    )
    print("Frames by kind:")
    for label, count in sorted(totals.items()):
        print(f"  {count:6d}  {label}")


def run_dry(backup: bytes) -> int:
    print("DRY RUN: simulated programmer and W25Q80, no USB access.")
    # Start from different firmware, so the simulated update has work to do.
    memory = bytearray(backup)
    memory[:0x8000] = bytes((index * 7) & 0xFF for index in range(0x8000))
    programmer = SimulatedProgrammer(jedec_id=SIMULATED_JEDEC_ID, memory=bytes(memory))
    write_phase_start: list[int] = []

    def open_simulated(policy: FramePolicy) -> Link:
        if policy is VTX_WRITE_POLICY:
            write_phase_start.append(len(programmer.sent))
        return simulated_link(programmer, policy)

    def confirm() -> bool:
        print("Dry run: confirmation would be asked here.")
        return True

    status = restore(
        open_simulated, backup, confirm=confirm, save=lambda _image, _chip: None
    )
    start = write_phase_start[0] if write_phase_start else len(programmer.sent)
    write_packets = programmer.sent[start:]
    print(
        f"\nWrite phase: {len(write_packets)} packets. SPI frames the flash would see:"
    )
    print_frames(frames_sent(write_packets))
    return status


def run_hardware(backup: bytes, *, assume_yes: bool) -> int:
    device = find_supported_programmer()
    if device is None:
        return 1
    with new_trace_path().open("a", encoding="utf-8") as trace_file:
        trace = make_trace(trace_file)
        return restore(
            lambda policy: open_link(device, trace, policy),
            backup,
            confirm=confirm_on_terminal(assume_yes=assume_yes),
            save=lambda image, chip: save_backup(image, chip, "before-restore"),
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("backup", type=Path, help="a 1 MiB backup from vtx_backup")
    parser.add_argument(
        "--dry-run", action="store_true", help="use the simulator instead of USB"
    )
    parser.add_argument(
        "--yes", action="store_true", help="do not ask before erasing and programming"
    )
    arguments = parser.parse_args()
    try:
        backup = arguments.backup.read_bytes()
    except OSError as error:
        print(f"Cannot read the backup: {error}")
        return 1
    try:
        if arguments.dry_run:
            return run_dry(backup)
        return run_hardware(backup, assume_yes=arguments.yes)
    # pyusb's USBError is an OSError, so it has to be caught before anything wider.
    except usb.core.USBError as error:
        if error.errno == EACCES:
            print(
                "USB permission denied: install packaging/70-hdzero-programmer.rules (see README)."
            )
            return 1
        print(f"USB error: {error}")
        print_earlier_errors(error)
    except (RestoreRefusedError, FlashNotReadyError) as error:
        print(f"Refused, nothing written: {error}")
        return 1
    except (ProgrammerError, ProtocolError, UnsafeCommandError, VerifyError) as error:
        print(f"Stopped: {error}")
        print_earlier_errors(error)
    if not arguments.dry_run:
        print(REPLUG_ADVICE)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
