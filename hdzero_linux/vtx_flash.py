"""Read-only access to the VTX flash, step for step as the official app does it.

The official HDZero Programmer (ch341.py: connect_vtx, flash_read_id,
flash_read_page) is the reference for every sequence here. This module can
send only two SPI opcodes, JEDEC ID (0x9F) and READ DATA (0x03), and only the
three pin states the official app uses, so it has no way to change the flash:
every erase or program command needs WRITE ENABLE (0x06) first, which it
cannot send.
"""

from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum

from hdzero_linux.ch341_protocol import (
    CMD_SPI_STREAM,
    CS_ASSERT_PACKET,
    CS_RELEASE,
    PACKET_LENGTH,
    STREAM_MSB_FIRST,
    decode_spi_response,
    set_output_packet,
    set_stream_packet,
    spi_stream_packets,
    split_usb_packets,
)


class FlashSwitch(IntEnum):
    """iSetDataOut values of flash_switch0/1/2 in the official ch341.py."""

    SWITCH0 = 0x4300
    SWITCH1 = 0x8300
    SWITCH2 = 0xC800


PIN_ENABLE = 0x03
PIN_DIRECTION = 0x0000FF00

# The official app calls CH341SetStream(0x81) before and (0x80) after every transfer.
STREAM_BEFORE_TRANSFER = 0x81
STREAM_AFTER_TRANSFER = 0x80
MSB_FIRST = bool(STREAM_BEFORE_TRANSFER & STREAM_MSB_FIRST)

OPCODE_READ_JEDEC_ID = 0x9F
OPCODE_READ_DATA = 0x03
READ_ONLY_OPCODES = frozenset({OPCODE_READ_JEDEC_ID, OPCODE_READ_DATA})

# flash_read_id in the official app clocks six 0x9F bytes and uses bytes 1-3.
JEDEC_ID_FRAME = bytes((OPCODE_READ_JEDEC_ID,)) * 6

VTX_FLASH_CHIPS = {
    0xEF4014: "Winbond W25Q80, 1 MiB",
    0x5E6014: "Zbit, 1 MiB",
    0x856014: "Puya, 1 MiB",
}
FLASH_SIZE = 1 << 20
PAGE_SIZE = 256
TARGET_ID_ADDRESS = 0x10000
READ_FILL_BYTE = 0xFF

ALLOWED_CONTROL_PACKETS = frozenset(
    {set_output_packet(PIN_ENABLE, PIN_DIRECTION, switch) for switch in FlashSwitch}
    | {
        set_stream_packet(STREAM_BEFORE_TRANSFER),
        set_stream_packet(STREAM_AFTER_TRANSFER),
    }
)


class UnsafeCommandError(RuntimeError):
    """A frame would send an SPI opcode outside READ_ONLY_OPCODES."""


class ProtocolError(RuntimeError):
    """The CH341 answered with an unexpected amount of data."""


def page_read_frame(address: int) -> bytes:
    """READ DATA of one page as flash_read_page clocks it: opcode, address, 0xFF fill."""
    return (
        bytes((OPCODE_READ_DATA,))
        + address.to_bytes(3, "big")
        + bytes((READ_FILL_BYTE,)) * PAGE_SIZE
    )


def is_allowed_spi_prefix(frame: bytes) -> bool:
    """frame is the start of (or all of) a JEDEC ID read or an aligned page read."""
    if not frame:
        return False
    if JEDEC_ID_FRAME.startswith(frame):
        return True
    address = int.from_bytes(frame[1:4].ljust(3, b"\x00"), "big")
    return (
        address % PAGE_SIZE == 0
        and address < FLASH_SIZE
        and page_read_frame(address).startswith(frame)
    )


def is_allowed_spi_frame(frame: bytes) -> bool:
    """Exactly the two frames the official app reads with: JEDEC ID and one page."""
    return frame == JEDEC_ID_FRAME or (
        len(frame) == len(page_read_frame(0)) and is_allowed_spi_prefix(frame)
    )


class OutgoingGuard:
    """Last gate before USB, checking every packet on its own.

    Outside a chip select it passes only the three official pin states, the two
    SetStream modes, the chip-select packet and chip-select release. Inside one,
    only SPI stream packets that keep the frame the start of an allowed frame,
    so a forbidden opcode is refused before its packet leaves. Releasing the
    chip select is always allowed. Nothing longer than one USB packet passes.
    """

    __slots__ = ("_frame",)

    def __init__(self) -> None:
        self._frame: bytes | None = None

    def check(self, packet: bytes) -> None:
        if len(packet) > PACKET_LENGTH:
            msg = f"refusing a {len(packet)}-byte write; one USB packet is at most {PACKET_LENGTH}"
            raise UnsafeCommandError(msg)
        if packet == CS_RELEASE:
            self._frame = None
            return
        if self._frame is None:
            if packet == CS_ASSERT_PACKET:
                self._frame = b""
            elif packet not in ALLOWED_CONTROL_PACKETS:
                msg = f"refusing unknown packet {packet[:12].hex(' ').upper()}"
                raise UnsafeCommandError(msg)
            return
        if len(packet) < 2 or packet[0] != CMD_SPI_STREAM:
            msg = f"refusing packet {packet[:12].hex(' ').upper()} while chip select is low"
            raise UnsafeCommandError(msg)
        frame = self._frame + decode_spi_response(packet[1:], msb_first=MSB_FIRST)
        if not is_allowed_spi_prefix(frame):
            msg = (
                f"refusing SPI frame {frame[:8].hex(' ').upper()} ({len(frame)} bytes)"
            )
            raise UnsafeCommandError(msg)
        self._frame = frame


@dataclass(frozen=True, slots=True)
class Link:
    """Packet transport to the programmer: real USB or the simulator.

    write sends one USB packet of at most 32 bytes, read returns one IN packet.
    """

    write: Callable[[bytes], None]
    read: Callable[[int], bytes]
    close: Callable[[], None]


def spi_transfer(link: Link, frame: bytes) -> bytes:
    """One full-duplex SPI transfer framed exactly like flash_read_id/flash_read_page."""
    if not is_allowed_spi_frame(frame):
        opcode = f"0x{frame[0]:02X}" if frame else "none"
        msg = f"refusing SPI frame with opcode {opcode} ({len(frame)} bytes); this tool only reads"
        raise UnsafeCommandError(msg)
    packets = split_usb_packets(spi_stream_packets(frame, msb_first=MSB_FIRST))
    link.write(set_stream_packet(STREAM_BEFORE_TRANSFER))
    try:
        raw = exchange_packets(link, packets)
    finally:
        # Also after a failure. Should this write fail as well, the first
        # error stays attached as __context__ and the CLI prints both.
        link.write(CS_RELEASE)
    link.write(set_stream_packet(STREAM_AFTER_TRANSFER))
    return decode_spi_response(raw, msb_first=MSB_FIRST)


def exchange_packets(link: Link, packets: list[bytes]) -> bytes:
    """Send the chip-select packet, then each SPI packet followed by reading its answer.

    The CH341 answers every SPI packet and holds only a few answers; when they
    are not collected it stops taking packets (a whole page read written at
    once stalled after 160 of 301 bytes). Reading each answer right away is
    what the kernel's spi-ch341 driver does.
    """
    chip_select, *data_packets = packets
    link.write(chip_select)
    raw = bytearray()
    for packet in data_packets:
        link.write(packet)
        expected = len(packet) - 1
        answer = link.read(PACKET_LENGTH)
        if len(answer) != expected:
            msg = f"expected {expected} bytes from the programmer, got {len(answer)}"
            raise ProtocolError(msg)
        raw += answer
    return bytes(raw)


def select_flash(link: Link, switch: FlashSwitch) -> None:
    """Set the programmer pins exactly like flash_switch0/1/2."""
    link.write(set_output_packet(PIN_ENABLE, PIN_DIRECTION, switch))


def read_jedec_id(link: Link) -> int:
    """JEDEC manufacturer and device ID of the selected flash chip."""
    response = spi_transfer(link, JEDEC_ID_FRAME)
    return int.from_bytes(response[1:4], "big")


def detect_vtx(link: Link) -> tuple[int, ...]:
    """Run the official connect_vtx sequence; leaves the pins at SWITCH2 like it does."""
    ids: list[int] = []
    for switch in FlashSwitch:
        select_flash(link, switch)
        ids.append(read_jedec_id(link))
    return tuple(ids)


def recognized_vtx_chip(ids: tuple[int, ...]) -> int | None:
    """The flash ID when connect_vtx would accept it as a VTX, else None."""
    if ids and len(set(ids)) == 1 and ids[0] in VTX_FLASH_CHIPS:
        return ids[0]
    return None


def read_page(link: Link, address: int) -> bytes:
    """READ DATA of one 256-byte page, framed like flash_read_page."""
    if address % PAGE_SIZE or not 0 <= address < FLASH_SIZE:
        msg = f"page address 0x{address:06X} is not a page inside the 1 MiB flash"
        raise ValueError(msg)
    frame = page_read_frame(address)
    return spi_transfer(link, frame)[len(frame) - PAGE_SIZE :]


def read_flash(link: Link, on_page: Callable[[int], None]) -> bytes:
    """Read the whole flash page by page; on_page gets each page address."""
    image = bytearray()
    for address in range(0, FLASH_SIZE, PAGE_SIZE):
        image += read_page(link, address)
        on_page(address)
    return bytes(image)
