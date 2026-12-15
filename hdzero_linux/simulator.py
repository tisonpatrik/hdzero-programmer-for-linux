"""In-process stand-in for the programmer with a VTX flash attached.

Used by --dry-run and the tests. It takes packets one at a time like the
CH341, and every simulated link passes them through its own OutgoingGuard,
just like a USB link. It is stricter than the chip about unread answers: a packet sent
while an answer is still waiting counts as a stall.

The flash behaves like the W25Q80 datasheet describes: a command runs when
chip select goes high; erase and program need WRITE ENABLE first; program can
only clear bits; while an erase or program is busy, everything except READ
STATUS is ignored and reads see an undriven bus (0xFF); the write enable latch
clears when the operation ends. Busy lasts busy_polls status reads.
"""

from collections import deque
from dataclasses import dataclass, field

from hdzero_linux.ch341_protocol import (
    CMD_SPI_STREAM,
    CS_ASSERT_PACKET,
    CS_RELEASE,
    decode_spi_response,
)
from hdzero_linux.vtx_flash import (
    MSB_FIRST,
    OPCODE_READ_DATA,
    OPCODE_READ_JEDEC_ID,
    PAGE_SIZE,
    READ_ONLY_POLICY,
    FramePolicy,
    Link,
    OutgoingGuard,
    ProtocolError,
    UnsafeCommandError,
)
from hdzero_linux.vtx_program import (
    OPCODE_ERASE_BLOCK_64K,
    OPCODE_ERASE_SECTOR_4K,
    OPCODE_PAGE_PROGRAM,
    OPCODE_READ_STATUS,
    OPCODE_WRITE_DISABLE,
    OPCODE_WRITE_ENABLE,
    STATUS_BUSY,
)

HIGH_Z = 0xFF
STATUS_WRITE_ENABLE_LATCH = 0x02
ADDRESSED_COMMAND_LENGTH = 4
ERASE_SIZES = {OPCODE_ERASE_BLOCK_64K: 0x10000, OPCODE_ERASE_SECTOR_4K: 0x1000}


@dataclass(slots=True)
class SimulatedProgrammer:
    jedec_id: int
    memory: bytes
    busy_polls: int = 3
    protection_bits: int = 0
    sent: list[bytes] = field(default_factory=list)
    replies: deque[bytes] = field(default_factory=deque)
    flash: bytearray = field(init=False)
    # Bytes clocked out since chip select went low; None while it is high.
    mosi: bytes | None = None
    write_enabled: bool = False
    busy_left: int = 0

    def __post_init__(self) -> None:
        self.flash = bytearray(self.memory)

    def status(self) -> int:
        return (
            (STATUS_BUSY if self.busy_left else 0)
            | (STATUS_WRITE_ENABLE_LATCH if self.write_enabled else 0)
            | self.protection_bits
        )


def flash_response(programmer: SimulatedProgrammer, frame: bytes) -> bytes:
    """What the flash drives on MISO while the bytes of frame are clocked."""
    opcode = frame[0]
    if opcode == OPCODE_READ_STATUS:
        reply = bytes((HIGH_Z,)) + bytes((programmer.status(),)) * len(frame)
    elif programmer.busy_left:
        reply = b""
    elif opcode == OPCODE_READ_JEDEC_ID:
        reply = bytes((HIGH_Z,)) + programmer.jedec_id.to_bytes(3, "big")
    elif opcode == OPCODE_READ_DATA:
        address = int.from_bytes(frame[1:4], "big")
        reply = bytes((HIGH_Z,)) * 4 + programmer.flash[address : address + len(frame)]
    elif opcode in {
        OPCODE_WRITE_ENABLE,
        OPCODE_WRITE_DISABLE,
        OPCODE_PAGE_PROGRAM,
        *ERASE_SIZES,
    }:
        reply = b""
    else:
        msg = f"simulated flash received unknown opcode 0x{opcode:02X}"
        raise UnsafeCommandError(msg)
    return reply.ljust(len(frame), bytes((HIGH_Z,)))[: len(frame)]


def execute(programmer: SimulatedProgrammer, frame: bytes) -> None:
    """Run a command when chip select goes high, as the flash does."""
    opcode = frame[0]
    if opcode == OPCODE_READ_STATUS:
        if programmer.busy_left:
            programmer.busy_left -= 1
            if not programmer.busy_left:
                programmer.write_enabled = False
        return
    if programmer.busy_left or opcode in {OPCODE_READ_JEDEC_ID, OPCODE_READ_DATA}:
        return
    if opcode in {OPCODE_WRITE_ENABLE, OPCODE_WRITE_DISABLE}:
        if len(frame) == 1:
            programmer.write_enabled = opcode == OPCODE_WRITE_ENABLE
        return
    if not programmer.write_enabled or programmer.protection_bits:
        return
    if modify_flash(programmer, frame):
        programmer.busy_left = programmer.busy_polls
        if not programmer.busy_left:
            programmer.write_enabled = False


def modify_flash(programmer: SimulatedProgrammer, frame: bytes) -> bool:
    """Erase or program for a write-enabled flash; False if the frame is not one."""
    opcode = frame[0]
    address = int.from_bytes(frame[1:4], "big")
    if opcode in ERASE_SIZES and len(frame) == ADDRESSED_COMMAND_LENGTH:
        size = ERASE_SIZES[opcode]
        start = address - address % size
        programmer.flash[start : start + size] = bytes((0xFF,)) * size
        return True
    if opcode == OPCODE_PAGE_PROGRAM and len(frame) > ADDRESSED_COMMAND_LENGTH:
        page = address - address % PAGE_SIZE
        for offset, value in enumerate(frame[ADDRESSED_COMMAND_LENGTH:]):
            # Past the end of the page the address wraps to its start.
            programmer.flash[page + (address + offset) % PAGE_SIZE] &= value
        return True
    return False


def handle_write(
    programmer: SimulatedProgrammer, guard: OutgoingGuard, packet: bytes
) -> None:
    guard.check(packet)
    if programmer.replies:
        msg = (
            f"simulated CH341 stalls: {len(programmer.replies)} answer(s) not read"
            " before the next packet"
        )
        raise ProtocolError(msg)
    programmer.sent.append(packet)
    if packet == CS_ASSERT_PACKET:
        programmer.mosi = b""
        return
    if packet == CS_RELEASE:
        if programmer.mosi is not None and len(programmer.mosi) > 0:
            execute(programmer, programmer.mosi)
        programmer.mosi = None
        return
    if packet[0] != CMD_SPI_STREAM:
        return
    if programmer.mosi is None:
        msg = "SPI stream packet without chip select"
        raise UnsafeCommandError(msg)
    clocked = programmer.mosi
    mosi = clocked + decode_spi_response(packet[1:], msb_first=MSB_FIRST)
    programmer.mosi = mosi
    miso = flash_response(programmer, mosi)[len(clocked) :]
    # The CH341 shifts LSB first, so MSB-first data arrives bit-reversed on the
    # wire; bit reversal is its own inverse, so the decoder also encodes.
    programmer.replies.append(decode_spi_response(miso, msb_first=MSB_FIRST))


def handle_read(programmer: SimulatedProgrammer, size: int) -> bytes:
    if not programmer.replies:
        msg = "simulated programmer has nothing to send"
        raise ProtocolError(msg)
    return programmer.replies.popleft()[:size]


def simulated_link(
    programmer: SimulatedProgrammer, policy: FramePolicy = READ_ONLY_POLICY
) -> Link:
    """A link with its own OutgoingGuard, like ch341_usb.open_link."""
    guard = OutgoingGuard(policy)

    def write(packet: bytes) -> None:
        try:
            handle_write(programmer, guard, packet)
        except ProtocolError as error:
            # A stall is the simulated USB write failing, as in ch341_usb.
            guard.stop(str(error))
            raise

    return Link(
        write=write,
        read=lambda size: handle_read(programmer, size),
        close=lambda: None,
        policy=policy,
    )


def frames_sent(packets: list[bytes]) -> list[bytes]:
    """The SPI frames the flash saw, one per chip select, decoded from packets."""
    frames: list[bytes] = []
    current: bytes | None = None
    for packet in packets:
        if packet == CS_ASSERT_PACKET:
            current = b""
        elif packet == CS_RELEASE:
            if current is not None and len(current) > 0:
                frames.append(current)
            current = None
        elif current is not None and packet[0] == CMD_SPI_STREAM:
            current += decode_spi_response(packet[1:], msb_first=MSB_FIRST)
    return frames
