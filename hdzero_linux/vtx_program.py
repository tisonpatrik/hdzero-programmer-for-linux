"""Writing the VTX flash, step for step as the official app's VTX update does it.

The official ch341.py (VTX_UPDATE: flash_erase_vtx, flash_write_target_id,
flash_write_fw) is the reference. Its sequence, per SPI frame:

    erase   06, D8 000000, 05.. until idle, 04
            06, 20 010000, 05.. until idle, 04
    target  06, 02 010000 + 1 byte, 04, 05.. until idle
    pages   06, 02 page + 256 bytes, 04, 05.. until idle, 03 page (read back)

VTX_WRITE_POLICY lets through exactly these frames and the reads, nothing
else: no chip erase, no status register write, no erase or program outside
0x000000-0x010FFF. Differences from the official app, all on the cautious
side: one status read before starting (refuses a busy or protected flash),
time limits on the busy waits, and each page read back is compared byte for
byte (the app only compares byte sums at the end) with a stop at the first
mismatch.

Known blind spot: whole-chip protection through the CMP bit (status register
2, opcode 0x35, which this policy does not send) leaves status register 1 at
0x00. Erase and program are then ignored, so the flash stays as it was and
the first page fails verification.
"""

import time
from collections.abc import Callable
from dataclasses import dataclass

from hdzero_linux.vtx_flash import (
    FLASH_SIZE,
    PAGE_SIZE,
    TARGET_ID_ADDRESS,
    FramePolicy,
    Link,
    ProtocolError,
    is_read_frame,
    is_read_prefix,
    read_page,
    spi_transfer,
)

OPCODE_WRITE_ENABLE = 0x06
OPCODE_WRITE_DISABLE = 0x04
OPCODE_READ_STATUS = 0x05
OPCODE_PAGE_PROGRAM = 0x02
OPCODE_ERASE_SECTOR_4K = 0x20
OPCODE_ERASE_BLOCK_64K = 0xD8

# flash_erase_vtx erases the 64 KiB block at 0 and the 4 KiB sector at the target ID.
FIRMWARE_AREA_SIZE = 0x10000
TARGET_ID_SECTOR_END = TARGET_ID_ADDRESS + 0x1000
ERASED = 0xFF

STATUS_BUSY = 0x01
# BP0-BP2, TB and SEC: any of them set and erase/program would be ignored.
STATUS_PROTECTION = 0x7C

WRITE_ENABLE_FRAME = bytes((OPCODE_WRITE_ENABLE,))
WRITE_DISABLE_FRAME = bytes((OPCODE_WRITE_DISABLE,))
READ_STATUS_FRAME = bytes((OPCODE_READ_STATUS, 0x00))
ERASE_FIRMWARE_FRAME = bytes((OPCODE_ERASE_BLOCK_64K, 0x00, 0x00, 0x00))
ERASE_TARGET_ID_FRAME = bytes((OPCODE_ERASE_SECTOR_4K, 0x01, 0x00, 0x00))
FIXED_WRITE_FRAMES = (
    WRITE_ENABLE_FRAME,
    WRITE_DISABLE_FRAME,
    READ_STATUS_FRAME,
    ERASE_FIRMWARE_FRAME,
    ERASE_TARGET_ID_FRAME,
)
PROGRAM_HEADER_LENGTH = 4

# W25Q80 worst cases: 64 KiB block erase 1-2 s, sector erase 0.4 s, page 3 ms.
ERASE_TIMEOUT_S = 10.0
PROGRAM_TIMEOUT_S = 1.0


class FlashTimeoutError(ProtocolError):
    """The flash stayed busy longer than its datasheet allows."""


class VerifyError(RuntimeError):
    """A page read back differs from what was written."""


class FlashNotReadyError(RuntimeError):
    """The flash is busy or write-protected before anything was written."""


def program_frame(address: int, data: bytes) -> bytes:
    """PAGE PROGRAM as flash_write_page clocks it: opcode, address, data."""
    return bytes((OPCODE_PAGE_PROGRAM,)) + address.to_bytes(3, "big") + data


def program_length_allowed(address: int, length: int) -> bool:
    """Frame lengths the official app programs at address (length counts the header)."""
    if address == TARGET_ID_ADDRESS:
        return length <= PROGRAM_HEADER_LENGTH + 1
    return (
        address % PAGE_SIZE == 0
        and address < FIRMWARE_AREA_SIZE
        and length <= PROGRAM_HEADER_LENGTH + PAGE_SIZE
    )


def is_write_prefix(frame: bytes) -> bool:
    """frame is the start of a read or of one of the official update frames."""
    if not frame:
        return False
    if is_read_prefix(frame) or any(
        allowed.startswith(frame) for allowed in FIXED_WRITE_FRAMES
    ):
        return True
    if frame[0] != OPCODE_PAGE_PROGRAM:
        return False
    address = int.from_bytes(frame[1:4].ljust(3, b"\x00"), "big")
    return program_length_allowed(address, len(frame))


def is_write_frame(frame: bytes) -> bool:
    """Exactly a read or one of the official update frames, whole."""
    if is_read_frame(frame) or frame in FIXED_WRITE_FRAMES:
        return True
    if len(frame) <= PROGRAM_HEADER_LENGTH or frame[0] != OPCODE_PAGE_PROGRAM:
        return False
    address = int.from_bytes(frame[1:4], "big")
    full_length = PROGRAM_HEADER_LENGTH + (
        1 if address == TARGET_ID_ADDRESS else PAGE_SIZE
    )
    return len(frame) == full_length and program_length_allowed(address, len(frame))


VTX_WRITE_POLICY = FramePolicy("VTX update", is_write_prefix, is_write_frame)


@dataclass(frozen=True, slots=True)
class FirmwareImage:
    """What the official update puts on the flash.

    firmware goes to 0x000000; target_id is the byte at 0x010000, None leaves
    it erased (0xFF), as on a VTX the official app never updated.
    """

    firmware: bytes
    target_id: int | None

    def __post_init__(self) -> None:
        # The official app refuses empty files and files of 64 KiB or more.
        if not 0 < len(self.firmware) < FIRMWARE_AREA_SIZE:
            msg = f"firmware must be 1 to {FIRMWARE_AREA_SIZE - 1} bytes, got {len(self.firmware)}"
            raise ValueError(msg)
        if self.target_id is not None and not 0 <= self.target_id < ERASED:
            msg = f"target ID must be 0x00-0xFE, got {self.target_id}"
            raise ValueError(msg)

    def pages(self) -> list[tuple[int, bytes]]:
        """(address, 256 bytes) for every page, the last padded with 0xFF like flash_write_page."""
        return [
            (
                address,
                self.firmware[address : address + PAGE_SIZE].ljust(
                    PAGE_SIZE, bytes((ERASED,))
                ),
            )
            for address in range(0, len(self.firmware), PAGE_SIZE)
        ]

    def expected_flash(self, before: bytes) -> bytes:
        """The whole flash after a successful update of a flash that held before."""
        image = bytearray(before)
        image[:FIRMWARE_AREA_SIZE] = self.firmware.ljust(
            FIRMWARE_AREA_SIZE, bytes((ERASED,))
        )
        image[TARGET_ID_ADDRESS:TARGET_ID_SECTOR_END] = bytes((ERASED,)) * (
            TARGET_ID_SECTOR_END - TARGET_ID_ADDRESS
        )
        if self.target_id is not None:
            image[TARGET_ID_ADDRESS] = self.target_id
        return bytes(image)


def image_from_backup(backup: bytes) -> FirmwareImage:
    """The update that turns a VTX flash back into backup.

    Refuses backups the official layout cannot reproduce: the sector at the
    target ID is erased whole, so its other bytes must be 0xFF.
    """
    if len(backup) != FLASH_SIZE:
        msg = f"a backup is {FLASH_SIZE} bytes, this one is {len(backup)}"
        raise ValueError(msg)
    rest_of_sector = backup[TARGET_ID_ADDRESS + 1 : TARGET_ID_SECTOR_END]
    if rest_of_sector.count(ERASED) != len(rest_of_sector):
        msg = (
            f"bytes 0x{TARGET_ID_ADDRESS + 1:05X}-0x{TARGET_ID_SECTOR_END - 1:05X}"
            " are not erased; the official update would erase them"
        )
        raise ValueError(msg)
    target_id = backup[TARGET_ID_ADDRESS]
    return FirmwareImage(
        firmware=backup[:FIRMWARE_AREA_SIZE].rstrip(bytes((ERASED,))),
        target_id=None if target_id == ERASED else target_id,
    )


def read_status(link: Link) -> int:
    """Status register 1, read like flash_is_busy (second byte of 05 00)."""
    return spi_transfer(link, READ_STATUS_FRAME)[1]


def wait_while_busy(
    link: Link, timeout_s: float, clock: Callable[[], float] = time.monotonic
) -> None:
    """flash_wait_busy, with a time limit the official loop does not have."""
    deadline = clock() + timeout_s
    while read_status(link) & STATUS_BUSY:
        if clock() > deadline:
            msg = f"flash still busy after {timeout_s} s"
            raise FlashTimeoutError(msg)


def check_ready(link: Link) -> int:
    """Read the status once before writing; refuse a busy or protected flash."""
    status = read_status(link)
    if status & STATUS_BUSY:
        msg = f"flash is busy before anything was sent (status 0x{status:02X})"
        raise FlashNotReadyError(msg)
    if status & STATUS_PROTECTION:
        msg = f"flash has write protection bits set (status 0x{status:02X})"
        raise FlashNotReadyError(msg)
    return status


def erase_vtx(link: Link, clock: Callable[[], float] = time.monotonic) -> None:
    """flash_erase_vtx: the 64 KiB firmware block, then the target ID sector."""
    for erase_frame in (ERASE_FIRMWARE_FRAME, ERASE_TARGET_ID_FRAME):
        spi_transfer(link, WRITE_ENABLE_FRAME)
        spi_transfer(link, erase_frame)
        wait_while_busy(link, ERASE_TIMEOUT_S, clock)
        spi_transfer(link, WRITE_DISABLE_FRAME)


def write_target_id(
    link: Link, target_id: int, clock: Callable[[], float] = time.monotonic
) -> None:
    """flash_write_target_id: one byte at 0x010000."""
    spi_transfer(link, WRITE_ENABLE_FRAME)
    spi_transfer(link, program_frame(TARGET_ID_ADDRESS, bytes((target_id,))))
    spi_transfer(link, WRITE_DISABLE_FRAME)
    wait_while_busy(link, PROGRAM_TIMEOUT_S, clock)


def write_page(
    link: Link,
    address: int,
    data: bytes,
    clock: Callable[[], float] = time.monotonic,
) -> None:
    """One iteration of flash_write_fw, with a byte-for-byte check of the read back."""
    spi_transfer(link, WRITE_ENABLE_FRAME)
    spi_transfer(link, program_frame(address, data))
    spi_transfer(link, WRITE_DISABLE_FRAME)
    wait_while_busy(link, PROGRAM_TIMEOUT_S, clock)
    written = read_page(link, address)
    if written != data:
        differing = sum(a != b for a, b in zip(written, data, strict=True))
        msg = f"page 0x{address:06X} reads back with {differing} wrong bytes"
        raise VerifyError(msg)


def write_vtx(
    link: Link,
    image: FirmwareImage,
    on_page: Callable[[int], None],
    clock: Callable[[], float] = time.monotonic,
) -> None:
    """The official VTX update. Starts erasing at once: call check_ready first."""
    erase_vtx(link, clock)
    if image.target_id is not None:
        write_target_id(link, image.target_id, clock)
    for address, data in image.pages():
        write_page(link, address, data, clock)
        on_page(address)
