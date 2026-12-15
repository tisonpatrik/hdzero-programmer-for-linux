"""In-process stand-in for the programmer with a VTX flash attached.

Used by --dry-run and the tests. It takes packets one at a time like the
CH341, passes each through the same OutgoingGuard as the USB link, and raises
on anything else, so a wrong packet shows up here before it can reach real
hardware. It is stricter than the chip about unread answers: a packet sent
while an answer is still waiting counts as a stall.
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
    Link,
    OutgoingGuard,
    ProtocolError,
    UnsafeCommandError,
)

HIGH_Z = 0xFF


@dataclass(slots=True)
class SimulatedProgrammer:
    jedec_id: int
    memory: bytes
    sent: list[bytes] = field(default_factory=list)
    replies: deque[bytes] = field(default_factory=deque)
    guard: OutgoingGuard = field(default_factory=OutgoingGuard)
    # Bytes clocked out since chip select went low; None while it is high.
    mosi: bytes | None = None


def flash_response(programmer: SimulatedProgrammer, frame: bytes) -> bytes:
    """What a SPI NOR flash drives on MISO while the bytes of frame are clocked."""
    opcode = frame[0]
    if opcode == OPCODE_READ_JEDEC_ID:
        reply = bytes((HIGH_Z,)) + programmer.jedec_id.to_bytes(3, "big")
    elif opcode == OPCODE_READ_DATA:
        address = int.from_bytes(frame[1:4], "big")
        reply = bytes((HIGH_Z,)) * 4 + programmer.memory[address : address + len(frame)]
    else:
        msg = f"simulated flash received forbidden opcode 0x{opcode:02X}"
        raise UnsafeCommandError(msg)
    return reply.ljust(len(frame), bytes((HIGH_Z,)))[: len(frame)]


def handle_write(programmer: SimulatedProgrammer, packet: bytes) -> None:
    programmer.guard.check(packet)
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


def simulated_link(programmer: SimulatedProgrammer) -> Link:
    return Link(
        write=lambda data: handle_write(programmer, data),
        read=lambda size: handle_read(programmer, size),
        close=lambda: None,
    )
