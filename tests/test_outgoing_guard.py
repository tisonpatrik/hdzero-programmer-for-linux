"""The last gate before USB lets through only what the read-only flow sends."""

import pytest

from hdzero_linux.ch341_protocol import (
    CMD_SPI_STREAM,
    CS_ASSERT_D0,
    CS_ASSERT_PACKET,
    CS_RELEASE,
    reverse_bits,
    set_output_packet,
    set_stream_packet,
    spi_stream_packets,
    split_usb_packets,
)
from hdzero_linux.simulator import SimulatedProgrammer, simulated_link
from hdzero_linux.vtx_flash import (
    FLASH_SIZE,
    JEDEC_ID_FRAME,
    READ_ONLY_POLICY,
    OutgoingGuard,
    UnsafeCommandError,
    detect_vtx,
    page_read_frame,
    read_flash,
)

# Every SPI NOR opcode that can change flash contents, status or mode
# (Winbond W25Q80 command set, shared by the Zbit and Puya parts).
STATE_CHANGING_OPCODES = frozenset({
    0x06, 0x50, 0x04, 0x01, 0x31, 0x11, 0x02, 0x32, 0x20, 0x52, 0xD8, 0xC7,
    0x60, 0x44, 0x42, 0x66, 0x99, 0xB9, 0xAB, 0x75, 0x7A, 0x77,
})  # fmt: skip


def spi_packets(frame: bytes) -> list[bytes]:
    """The USB packets of one chip-select + SPI stream, chip select first."""
    return split_usb_packets(spi_stream_packets(frame, msb_first=True))


def feed(guard: OutgoingGuard, packets: list[bytes]) -> None:
    for packet in packets:
        guard.check(packet)


def test_everything_a_full_backup_sends_is_allowed() -> None:
    programmer = SimulatedProgrammer(jedec_id=0xEF4014, memory=bytes(FLASH_SIZE))
    link = simulated_link(programmer)
    detect_vtx(link)
    read_flash(link, lambda _address: None)
    feed(OutgoingGuard(READ_ONLY_POLICY), programmer.sent)


@pytest.mark.parametrize("opcode", sorted(STATE_CHANGING_OPCODES))
def test_state_changing_opcodes_never_pass(opcode: int) -> None:
    guard = OutgoingGuard(READ_ONLY_POLICY)
    chip_select, first_spi_packet = spi_packets(bytes((opcode, 0x00, 0x00, 0x00)))
    guard.check(chip_select)
    with pytest.raises(UnsafeCommandError):
        guard.check(first_spi_packet)


def test_the_whole_page_buffer_in_one_write_is_refused() -> None:
    # This is what stalled the CH341: 301 bytes written before any answer was read.
    with pytest.raises(UnsafeCommandError, match="at most 32"):
        OutgoingGuard(READ_ONLY_POLICY).check(
            spi_stream_packets(page_read_frame(0), msb_first=True)
        )


@pytest.mark.parametrize(
    "packet",
    [
        set_output_packet(0x03, 0xFF00, 0xC200),
        set_output_packet(0x03, 0xFF00, 0x0000),
        set_output_packet(0x1F, 0xFFFFFF, 0x4300),
        set_stream_packet(0x82),
        set_stream_packet(0x84),
        CS_ASSERT_D0,
        b"",
        bytes(32),
        bytes.fromhex("A8 F9 F9 F9"),
    ],
)
def test_unknown_packets_never_pass(packet: bytes) -> None:
    with pytest.raises(UnsafeCommandError):
        OutgoingGuard(READ_ONLY_POLICY).check(packet)


@pytest.mark.parametrize(
    "packet",
    [
        set_output_packet(0x03, 0xFF00, 0xC800),
        set_stream_packet(0x80),
        CS_ASSERT_PACKET,
        bytes((CMD_SPI_STREAM,)),
    ],
)
def test_only_spi_data_passes_while_chip_select_is_low(packet: bytes) -> None:
    guard = OutgoingGuard(READ_ONLY_POLICY)
    guard.check(CS_ASSERT_PACKET)
    with pytest.raises(UnsafeCommandError):
        guard.check(packet)


@pytest.mark.parametrize(
    "frame",
    [
        JEDEC_ID_FRAME + bytes((0x9F,)),
        page_read_frame(0x000080),
        page_read_frame(FLASH_SIZE),
        page_read_frame(0x000000)[:4] + bytes((0x06,)) * 256,
        page_read_frame(0x000000) + bytes((0xFF,)),
    ],
)
def test_malformed_read_frames_never_pass(frame: bytes) -> None:
    with pytest.raises(UnsafeCommandError):
        feed(OutgoingGuard(READ_ONLY_POLICY), spi_packets(frame))


def test_chip_select_release_always_passes_and_resets_the_frame() -> None:
    guard = OutgoingGuard(READ_ONLY_POLICY)
    feed(guard, spi_packets(JEDEC_ID_FRAME)[:1])
    guard.check(CS_RELEASE)
    guard.check(CS_RELEASE)
    feed(guard, [*spi_packets(page_read_frame(0)), CS_RELEASE])


def test_wrong_bit_order_could_not_turn_reads_into_writes() -> None:
    # If the MSB-first assumption were wrong, the flash would see the mirrored
    # opcodes; they must not change anything either.
    for opcode in (JEDEC_ID_FRAME[0], page_read_frame(0)[0]):
        assert opcode not in STATE_CHANGING_OPCODES
        assert reverse_bits(opcode) not in STATE_CHANGING_OPCODES
