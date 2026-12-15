"""Packet bytes must match what WCH's libch347 and the Linux spi-ch341 driver send."""

import pytest

from hdzero_linux.ch341_protocol import (
    CS_ASSERT_D0,
    CS_RELEASE,
    chip_version_supported,
    parse_spi_stream_packets,
    reverse_bits,
    set_output_packet,
    set_stream_packet,
    spi_response_lengths,
    spi_stream_packets,
)


@pytest.mark.parametrize(
    ("data", "expected"),
    [
        (0x4300, "A1 6A 03 43 FF 00 00 00 00 00 00"),
        (0x8300, "A1 6A 03 83 FF 00 00 00 00 00 00"),
        (0xC800, "A1 6A 03 C8 FF 00 00 00 00 00 00"),
        (0xC200, "A1 6A 03 C2 FF 00 00 00 00 00 00"),
    ],
)
def test_set_output_matches_libch347_layout(data: int, expected: str) -> None:
    assert set_output_packet(0x03, 0x0000FF00, data) == bytes.fromhex(expected)


def test_set_output_masks_like_libch347() -> None:
    # Byte 3 drops bit 4 of data[15:8], byte 4 forces bit 4 of dir[15:8].
    assert set_output_packet(0xFF, 0x00000000, 0x0FFFFF) == bytes.fromhex(
        "A1 6A 1F EF 10 FF 00 0F 00 00 00"
    )


def test_set_stream_sends_only_the_speed_bits() -> None:
    assert set_stream_packet(0x81) == bytes.fromhex("AA 61 00")
    assert set_stream_packet(0x80) == bytes.fromhex("AA 60 00")


def test_chip_select_packets_match_spi_ch341() -> None:
    assert bytes.fromhex("AB B6 7F 20") == CS_ASSERT_D0
    assert bytes.fromhex("AB B7 20") == CS_RELEASE


def test_reverse_bits() -> None:
    assert reverse_bits(0x01) == 0x80
    assert reverse_bits(0x9F) == 0xF9
    assert all(reverse_bits(reverse_bits(value)) == value for value in range(256))


def test_jedec_id_frame_encoding() -> None:
    buffer = spi_stream_packets(bytes((0x9F,)) * 6, msb_first=True)
    assert buffer[:32] == CS_ASSERT_D0 + bytes(28)
    assert buffer[32:] == bytes.fromhex("A8 F9 F9 F9 F9 F9 F9")


def test_page_read_frame_is_split_into_31_byte_packets() -> None:
    frame = bytes((0x03, 0x01, 0x00, 0x00)) + bytes((0xFF,)) * 256
    buffer = spi_stream_packets(frame, msb_first=True)
    assert len(buffer) == 32 + 8 * 32 + 1 + 12
    assert [buffer[offset] for offset in range(32, len(buffer), 32)] == [0xA8] * 9
    assert buffer[33:37] == bytes((0xC0, 0x80, 0x00, 0x00))
    assert spi_response_lengths(len(frame)) == [31] * 8 + [12]


def test_parse_is_the_inverse_of_encode() -> None:
    frame = bytes(range(200))
    assert (
        parse_spi_stream_packets(
            spi_stream_packets(frame, msb_first=True), msb_first=True
        )
        == frame
    )


def test_parse_rejects_buffers_without_chip_select() -> None:
    with pytest.raises(ValueError, match="chip-select"):
        parse_spi_stream_packets(bytes.fromhex("A8 F9"), msb_first=True)


@pytest.mark.parametrize(
    ("version", "supported"),
    [(0x10, False), (0x20, False), (0x24, True), (0x27, False), (0x30, True)],
)
def test_chip_versions(version: int, supported: bool) -> None:
    assert chip_version_supported(version) is supported
