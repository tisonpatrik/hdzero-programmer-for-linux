"""The read-only VTX sequences against the simulated programmer."""

import pytest

from hdzero_linux.ch341_protocol import (
    CMD_SPI_STREAM,
    CS_ASSERT_PACKET,
    CS_RELEASE,
    decode_spi_response,
    set_output_packet,
    set_stream_packet,
    spi_stream_packets,
    split_usb_packets,
)
from hdzero_linux.simulator import SimulatedProgrammer, simulated_link
from hdzero_linux.vtx_flash import (
    FLASH_SIZE,
    JEDEC_ID_FRAME,
    MSB_FIRST,
    PAGE_SIZE,
    READ_ONLY_OPCODES,
    Link,
    ProtocolError,
    UnsafeCommandError,
    detect_vtx,
    page_read_frame,
    read_flash,
    read_jedec_id,
    read_page,
    recognized_vtx_chip,
    spi_transfer,
)

W25Q80 = 0xEF4014


def make_programmer(jedec_id: int = W25Q80) -> SimulatedProgrammer:
    memory = bytes((index * 7) & 0xFF for index in range(FLASH_SIZE))
    return SimulatedProgrammer(jedec_id=jedec_id, memory=memory)


def test_jedec_id_transfer_follows_the_official_order() -> None:
    programmer = make_programmer()
    assert read_jedec_id(simulated_link(programmer)) == W25Q80
    assert programmer.sent == [
        set_stream_packet(0x81),
        CS_ASSERT_PACKET,
        bytes((CMD_SPI_STREAM,)) + bytes((0xF9,)) * 6,
        CS_RELEASE,
        set_stream_packet(0x80),
    ]


def test_page_read_goes_out_as_the_official_buffer_split_into_usb_packets() -> None:
    programmer = make_programmer()
    read_page(simulated_link(programmer), 0x1200)
    official_buffer = spi_stream_packets(page_read_frame(0x1200), msb_first=True)
    assert len(official_buffer) == 301
    assert programmer.sent[1:-2] == split_usb_packets(official_buffer)
    assert b"".join(programmer.sent[1:-2]) == official_buffer


def test_every_answer_is_read_before_the_next_packet() -> None:
    programmer = make_programmer()
    link = simulated_link(programmer)
    steps: list[str] = []

    def write(packet: bytes) -> None:
        steps.append("A8" if packet[0] == CMD_SPI_STREAM else "ctl")
        link.write(packet)

    def read(size: int) -> bytes:
        steps.append("in")
        return link.read(size)

    read_page(Link(write=write, read=read, close=link.close, policy=link.policy), 0)
    assert steps == ["ctl", "ctl"] + ["A8", "in"] * 9 + ["ctl", "ctl"]


def test_simulator_stalls_like_the_chip_when_answers_pile_up() -> None:
    programmer = make_programmer()
    link = simulated_link(programmer)
    packets = split_usb_packets(spi_stream_packets(page_read_frame(0), msb_first=True))
    link.write(packets[0])
    link.write(packets[1])
    with pytest.raises(ProtocolError, match="stalls"):
        link.write(packets[2])


def test_detection_uses_the_three_official_pin_states_in_order() -> None:
    programmer = make_programmer()
    ids = detect_vtx(simulated_link(programmer))
    assert ids == (W25Q80, W25Q80, W25Q80)
    assert recognized_vtx_chip(ids) == W25Q80
    pin_packets = [data for data in programmer.sent if data[0] == 0xA1]
    assert pin_packets == [
        set_output_packet(0x03, 0xFF00, value) for value in (0x4300, 0x8300, 0xC800)
    ]


@pytest.mark.parametrize(
    "ids", [(0xFFFFFF,) * 3, (0x000000,) * 3, (W25Q80, W25Q80, 0xEF4018), ()]
)
def test_unknown_or_inconsistent_ids_are_not_a_vtx(ids: tuple[int, ...]) -> None:
    assert recognized_vtx_chip(ids) is None


def test_full_read_returns_the_flash_contents() -> None:
    programmer = make_programmer()
    assert (
        read_flash(simulated_link(programmer), lambda _address: None)
        == programmer.memory
    )


def test_full_read_sends_only_read_only_opcodes() -> None:
    programmer = make_programmer()
    read_flash(simulated_link(programmer), lambda _address: None)
    first_spi_packets = [
        programmer.sent[index + 1]
        for index, packet in enumerate(programmer.sent)
        if packet == CS_ASSERT_PACKET
    ]
    opcodes = {
        decode_spi_response(packet[1:2], msb_first=MSB_FIRST)[0]
        for packet in first_spi_packets
    }
    assert len(first_spi_packets) == FLASH_SIZE // PAGE_SIZE
    assert opcodes <= READ_ONLY_OPCODES


@pytest.mark.parametrize(
    "opcode", [0x06, 0x50, 0x01, 0x02, 0x20, 0x52, 0xD8, 0xC7, 0x60, 0xB9]
)
def test_write_and_erase_opcodes_are_refused_before_anything_is_sent(
    opcode: int,
) -> None:
    programmer = make_programmer()
    with pytest.raises(UnsafeCommandError):
        spi_transfer(simulated_link(programmer), bytes((opcode, 0, 0, 0)))
    assert programmer.sent == []


def test_chip_select_is_released_when_the_response_is_short() -> None:
    programmer = make_programmer()
    link = simulated_link(programmer)
    truncated = Link(
        write=link.write,
        read=lambda size: link.read(size)[:-1],
        close=link.close,
        policy=link.policy,
    )
    with pytest.raises(ProtocolError):
        read_jedec_id(truncated)
    assert programmer.sent[-1] == CS_RELEASE


@pytest.mark.parametrize(
    "frame",
    [
        JEDEC_ID_FRAME[:5],
        JEDEC_ID_FRAME + bytes((0x9F,)),
        page_read_frame(0)[:-1],
        page_read_frame(0) + bytes((0xFF,)),
        page_read_frame(0x80),
    ],
)
def test_frames_other_than_the_official_two_are_refused_before_anything_is_sent(
    frame: bytes,
) -> None:
    programmer = make_programmer()
    with pytest.raises(UnsafeCommandError):
        spi_transfer(simulated_link(programmer), frame)
    assert programmer.sent == []


def test_first_error_survives_a_failed_chip_select_release() -> None:
    programmer = make_programmer()
    link = simulated_link(programmer)

    def write(packet: bytes) -> None:
        if packet == CS_RELEASE:
            msg = "release failed"
            raise ProtocolError(msg)
        link.write(packet)

    broken = Link(
        write=write,
        read=lambda size: link.read(size)[:-1],
        close=link.close,
        policy=link.policy,
    )
    with pytest.raises(ProtocolError, match="release failed") as caught:
        read_jedec_id(broken)
    assert "expected 6 bytes" in str(caught.value.__context__)


@pytest.mark.parametrize("address", [-PAGE_SIZE, 1, FLASH_SIZE])
def test_read_page_rejects_addresses_outside_the_flash(address: int) -> None:
    with pytest.raises(ValueError, match="page"):
        read_page(simulated_link(make_programmer()), address)
