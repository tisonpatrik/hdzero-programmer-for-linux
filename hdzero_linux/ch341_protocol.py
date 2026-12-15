"""Byte-level encoding of the CH341 commands the HDZero programmer uses.

Pure functions only; nothing here talks to hardware. Every layout was checked
against WCH's own Linux library (libch347.so: CH34xSetOutput, CH34xSetStream,
CH34xStreamSPIx) and against the mainline Linux spi-ch341 driver, which build
the same packets the Windows CH341DLL.DLL is called for in ch341.py.
"""

VENDOR_ID = 0x1A86
PRODUCT_ID = 0x5512
INTERFACE = 0
ENDPOINT_OUT = 0x02
ENDPOINT_IN = 0x82
PACKET_LENGTH = 32
SPI_CHUNK = PACKET_LENGTH - 1

REQUEST_TYPE_VENDOR_IN = 0xC0
REQUEST_READ_VERSION = 0x5F
VERSION_LENGTH = 8

CMD_SET_OUTPUT = 0xA1
CMD_SPI_STREAM = 0xA8
CMD_I2C_STREAM = 0xAA
CMD_UIO_STREAM = 0xAB
I2C_STM_SET = 0x60
I2C_STM_END = 0x00
UIO_STM_OUT = 0x80
UIO_STM_DIR = 0x40
UIO_STM_END = 0x20

STREAM_MSB_FIRST = 0x80

# Chip select on pin D0 (CH341StreamSPI4 iChipSelect = 0x80): D0 low, D1-D5 high,
# D0-D5 driven as outputs. Release raises D0 again and leaves the direction as is.
CS_ASSERT_D0 = bytes((
    CMD_UIO_STREAM,
    UIO_STM_OUT | 0x36,
    UIO_STM_DIR | 0x3F,
    UIO_STM_END,
))
CS_RELEASE = bytes((CMD_UIO_STREAM, UIO_STM_OUT | 0x37, UIO_STM_END))
# CH341StreamSPIx sends the chip select padded to a whole USB packet, so each
# SPI stream packet after it starts on a packet boundary.
CS_ASSERT_PACKET = CS_ASSERT_D0.ljust(PACKET_LENGTH, b"\x00")


def reverse_bits(value: int) -> int:
    """Mirror the bit order of one byte (the CH341 shifts SPI data LSB first)."""
    return int(f"{value:08b}"[::-1], 2)


BIT_REVERSE_TABLE = bytes(reverse_bits(value) for value in range(256))


def set_output_packet(enable: int, direction: int, data: int) -> bytes:
    """Encode CH341SetOutput(iEnable, iSetDirOut, iSetDataOut)."""
    return bytes((
        CMD_SET_OUTPUT,
        0x6A,
        enable & 0x1F,
        (data >> 8) & 0xEF,
        ((direction >> 8) | 0x10) & 0xFF,
        data & 0xFF,
        direction & 0xFF,
        (data >> 16) & 0x0F,
        0x00,
        0x00,
        0x00,
    ))


def set_stream_packet(mode: int) -> bytes:
    """Encode CH341SetStream(iMode); bit 7 (SPI bit order) stays on the host."""
    return bytes((CMD_I2C_STREAM, I2C_STM_SET | (mode & 0x0F), I2C_STM_END))


def spi_stream_packets(frame: bytes, *, msb_first: bool) -> bytes:
    """Encode one CH341StreamSPI4(0x80, ...) transfer as a single bulk OUT buffer.

    The chip-select command fills the first 32-byte packet; each following
    packet is CMD_SPI_STREAM plus up to 31 data bytes.
    """
    buffer = bytearray(CS_ASSERT_PACKET)
    for start in range(0, len(frame), SPI_CHUNK):
        chunk = frame[start : start + SPI_CHUNK]
        buffer.append(CMD_SPI_STREAM)
        buffer += chunk.translate(BIT_REVERSE_TABLE) if msb_first else chunk
    return bytes(buffer)


def parse_spi_stream_packets(buffer: bytes, *, msb_first: bool) -> bytes:
    """Inverse of spi_stream_packets: recover the SPI frame from a bulk OUT buffer.

    Raises ValueError for anything that is not exactly one chip-select packet
    followed by SPI stream packets.
    """
    if buffer[:PACKET_LENGTH] != CS_ASSERT_PACKET:
        msg = "buffer does not start with the D0 chip-select packet"
        raise ValueError(msg)
    frame = bytearray()
    for start in range(PACKET_LENGTH, len(buffer), PACKET_LENGTH):
        packet = buffer[start : start + PACKET_LENGTH]
        if packet[0] != CMD_SPI_STREAM or len(packet) < 2:
            msg = f"malformed SPI stream packet at offset {start}"
            raise ValueError(msg)
        frame += packet[1:]
    if not frame:
        msg = "SPI stream buffer carries no data"
        raise ValueError(msg)
    return decode_spi_response(bytes(frame), msb_first=msb_first)


def split_usb_packets(buffer: bytes) -> list[bytes]:
    """The 32-byte packets a bulk OUT buffer is made of on the full-speed bus."""
    return [
        buffer[start : start + PACKET_LENGTH]
        for start in range(0, len(buffer), PACKET_LENGTH)
    ]


def spi_response_lengths(frame_length: int) -> list[int]:
    """Bytes the CH341 returns for each SPI stream packet of a frame."""
    return [
        min(SPI_CHUNK, frame_length - start)
        for start in range(0, frame_length, SPI_CHUNK)
    ]


def decode_spi_response(raw: bytes, *, msb_first: bool) -> bytes:
    """Undo the host-side bit reversal on data clocked in from the flash."""
    return raw.translate(BIT_REVERSE_TABLE) if msb_first else raw


def chip_version_supported(version: int) -> bool:
    """Chip revisions whose SPI stream layout matches spi_stream_packets.

    libch347 refuses revisions up to 0x1F and 0x25-0x2F, and pads revision 0x20
    with extra empty packets that this module does not implement.
    """
    return version > 0x20 and not 0x25 <= version <= 0x2F
