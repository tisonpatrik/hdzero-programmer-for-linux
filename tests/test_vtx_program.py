"""Writing the VTX flash: the policy, the official sequence and the restore flow."""

from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

from hdzero_linux.ch341_protocol import (
    CMD_SET_OUTPUT,
    CS_ASSERT_PACKET,
    CS_RELEASE,
    set_stream_packet,
    spi_stream_packets,
    split_usb_packets,
)
from hdzero_linux.simulator import SimulatedProgrammer, frames_sent, simulated_link
from hdzero_linux.vtx_flash import (
    FLASH_SIZE,
    JEDEC_ID_FRAME,
    PAGE_SIZE,
    READ_ONLY_POLICY,
    TARGET_ID_ADDRESS,
    FramePolicy,
    Link,
    OutgoingGuard,
    ProtocolError,
    UnsafeCommandError,
    page_read_frame,
    read_page,
    spi_transfer,
)
from hdzero_linux.vtx_program import (
    ERASE_FIRMWARE_FRAME,
    ERASE_TARGET_ID_FRAME,
    READ_STATUS_FRAME,
    VTX_WRITE_POLICY,
    WRITE_DISABLE_FRAME,
    WRITE_ENABLE_FRAME,
    FirmwareImage,
    FlashNotReadyError,
    FlashTimeoutError,
    VerifyError,
    check_ready,
    image_from_backup,
    program_frame,
    wait_while_busy,
    write_vtx,
)
from hdzero_linux.vtx_restore import RestoreRefusedError, restore

W25Q80 = 0xEF4014
ERASED = 0xFF
SECTOR_END = TARGET_ID_ADDRESS + 0x1000


def flash_with_firmware(firmware: bytes, extra: bytes = b"") -> bytes:
    """A 1 MiB flash: firmware at 0, rest erased, extra placed at 0x020000."""
    image = bytearray((ERASED,)) * FLASH_SIZE
    image[: len(firmware)] = firmware
    image[0x20000 : 0x20000 + len(extra)] = extra
    return bytes(image)


def make_programmer(memory: bytes, busy_polls: int = 2) -> SimulatedProgrammer:
    return SimulatedProgrammer(jedec_id=W25Q80, memory=memory, busy_polls=busy_polls)


def write_link(programmer: SimulatedProgrammer) -> Link:
    return simulated_link(programmer, VTX_WRITE_POLICY)


def official_frames(image: FirmwareImage, busy_polls: int) -> list[bytes]:
    """The frames ch341.py's VTX_UPDATE sends, polls included."""
    polls = [READ_STATUS_FRAME] * (busy_polls + 1)
    frames: list[bytes] = [
        WRITE_ENABLE_FRAME,
        ERASE_FIRMWARE_FRAME,
        *polls,
        WRITE_DISABLE_FRAME,
        WRITE_ENABLE_FRAME,
        ERASE_TARGET_ID_FRAME,
        *polls,
        WRITE_DISABLE_FRAME,
    ]
    if image.target_id is not None:
        frames += [
            WRITE_ENABLE_FRAME,
            program_frame(TARGET_ID_ADDRESS, bytes((image.target_id,))),
            WRITE_DISABLE_FRAME,
            *polls,
        ]
    for address, data in image.pages():
        frames += [
            WRITE_ENABLE_FRAME,
            program_frame(address, data),
            WRITE_DISABLE_FRAME,
            *polls,
            page_read_frame(address),
        ]
    return frames


FIRMWARE = bytes((index * 13 + 5) & 0xFF for index in range(700))
OLD_FIRMWARE = bytes((index * 7) & 0xFF for index in range(0x3000))


# --- policy ---------------------------------------------------------------

OFFICIAL_WRITE_FRAMES = [
    WRITE_ENABLE_FRAME,
    WRITE_DISABLE_FRAME,
    READ_STATUS_FRAME,
    ERASE_FIRMWARE_FRAME,
    ERASE_TARGET_ID_FRAME,
    program_frame(0x000000, bytes(PAGE_SIZE)),
    program_frame(0x00FF00, bytes(range(256))),
    program_frame(TARGET_ID_ADDRESS, bytes((0x5A,))),
]

REFUSED_WRITE_FRAMES = [
    bytes((0xC7,)),  # chip erase
    bytes((0x60,)),  # chip erase
    bytes((0x01, 0x00)),  # write status register
    bytes((0x01, 0x00, 0x00)),
    bytes((0x31, 0x00)),  # write status register 2
    bytes((0x50,)),  # volatile status write enable
    bytes((0x52, 0x00, 0x00, 0x00)),  # 32 KiB block erase
    bytes((0xD8, 0x01, 0x00, 0x00)),  # 64 KiB erase elsewhere
    bytes((0xD8, 0x0F, 0x00, 0x00)),
    bytes((0x20, 0x00, 0x00, 0x00)),  # sector erase elsewhere
    bytes((0x20, 0x01, 0x10, 0x00)),
    bytes((0x44, 0x00, 0x10, 0x00)),  # security register erase
    bytes((0x42, 0x00, 0x10, 0x00)),  # security register program
    bytes((0xB9,)),  # power down
    bytes((0x66,)),  # reset enable
    bytes((0x99,)),  # reset
    bytes((0x06, 0x00)),
    program_frame(0x010000, bytes(PAGE_SIZE)),  # firmware page at the target ID
    program_frame(0x010100, bytes(PAGE_SIZE)),
    program_frame(0x020000, bytes(PAGE_SIZE)),
    program_frame(0x000080, bytes(PAGE_SIZE)),  # unaligned
    program_frame(TARGET_ID_ADDRESS, bytes(2)),
]
# The start of an allowed page program, cut short: whole frames like these are
# refused before sending, but packet by packet they are a prefix of an allowed
# frame, and a flash runs a cut-short program on the same page anyway.
SHORTENED_PROGRAMS = [
    program_frame(0x000000, bytes(PAGE_SIZE - 1)),
    program_frame(0x000000, b""),
]


@pytest.mark.parametrize("frame", OFFICIAL_WRITE_FRAMES)
def test_write_policy_allows_each_official_update_frame(frame: bytes) -> None:
    assert VTX_WRITE_POLICY.allows_frame(frame)
    programmer = make_programmer(bytes((ERASED,)) * FLASH_SIZE)
    spi_transfer(write_link(programmer), frame)
    assert frames_sent(programmer.sent) == [frame]


@pytest.mark.parametrize("frame", OFFICIAL_WRITE_FRAMES)
def test_read_only_policy_still_refuses_every_write_frame(frame: bytes) -> None:
    programmer = make_programmer(bytes((ERASED,)) * FLASH_SIZE)
    with pytest.raises(UnsafeCommandError):
        spi_transfer(simulated_link(programmer), frame)
    assert programmer.sent == []


@pytest.mark.parametrize("frame", REFUSED_WRITE_FRAMES + SHORTENED_PROGRAMS)
def test_write_policy_refuses_everything_else_before_sending(frame: bytes) -> None:
    assert not VTX_WRITE_POLICY.allows_frame(frame)
    programmer = make_programmer(bytes((ERASED,)) * FLASH_SIZE)
    with pytest.raises(UnsafeCommandError):
        spi_transfer(write_link(programmer), frame)
    assert programmer.sent == []


@pytest.mark.parametrize("frame", [f for f in REFUSED_WRITE_FRAMES if len(f) > 1])
def test_write_guard_stops_refused_frames_at_the_first_packet(frame: bytes) -> None:
    # Bypass spi_transfer: the per-packet guard alone must stop the frame.
    guard = OutgoingGuard(VTX_WRITE_POLICY)
    chip_select, *data_packets = split_usb_packets(
        spi_stream_packets(frame, msb_first=True)
    )
    guard.check(chip_select)
    with pytest.raises(UnsafeCommandError):
        for packet in data_packets:
            guard.check(packet)


@pytest.mark.parametrize("frame", SHORTENED_PROGRAMS)
def test_a_cut_short_program_stays_on_an_allowed_page(frame: bytes) -> None:
    assert VTX_WRITE_POLICY.allows_prefix(frame)
    assert not VTX_WRITE_POLICY.allows_frame(frame)
    assert int.from_bytes(frame[1:4], "big") == 0x000000


def test_write_policy_reads_like_the_read_only_one() -> None:
    for frame in (JEDEC_ID_FRAME, page_read_frame(0), page_read_frame(0xFFF00)):
        assert VTX_WRITE_POLICY.allows_frame(frame)
        assert READ_ONLY_POLICY.allows_frame(frame)


# --- simulated flash ------------------------------------------------------


def test_simulated_flash_ignores_program_without_write_enable() -> None:
    programmer = make_programmer(bytes((ERASED,)) * FLASH_SIZE)
    spi_transfer(write_link(programmer), program_frame(0, bytes(PAGE_SIZE)))
    assert programmer.flash[:PAGE_SIZE] == bytes((ERASED,)) * PAGE_SIZE


def test_simulated_flash_program_only_clears_bits() -> None:
    programmer = make_programmer(bytes((0b1010_1010,)) * FLASH_SIZE, busy_polls=0)
    link = write_link(programmer)
    spi_transfer(link, WRITE_ENABLE_FRAME)
    spi_transfer(link, program_frame(0, bytes((0b1100_1100,)) * PAGE_SIZE))
    assert programmer.flash[0] == 0b1000_1000


def test_simulated_flash_is_busy_and_ignores_commands_until_polled_idle() -> None:
    programmer = make_programmer(bytes(FLASH_SIZE), busy_polls=2)
    link = write_link(programmer)
    spi_transfer(link, WRITE_ENABLE_FRAME)
    spi_transfer(link, ERASE_FIRMWARE_FRAME)
    spi_transfer(
        link, WRITE_DISABLE_FRAME
    )  # ignored while busy, like the datasheet says
    assert read_page(link, 0) == bytes((ERASED,)) * PAGE_SIZE  # undriven bus
    statuses = [spi_transfer(link, READ_STATUS_FRAME)[1] for _ in range(3)]
    assert statuses == [0x03, 0x03, 0x00]
    assert programmer.flash[:0x10000] == bytes((ERASED,)) * 0x10000
    assert programmer.flash[0x10000:0x10010] == bytes(16)


# --- the official sequence ------------------------------------------------


@pytest.mark.parametrize("target_id", [None, 0x5A])
@pytest.mark.parametrize("busy_polls", [0, 3])
def test_update_sends_exactly_the_official_frames(
    target_id: int | None, busy_polls: int
) -> None:
    image = FirmwareImage(firmware=FIRMWARE, target_id=target_id)
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE), busy_polls)
    write_vtx(write_link(programmer), image, lambda _address: None)
    assert frames_sent(programmer.sent) == official_frames(image, busy_polls)


@pytest.mark.parametrize("target_id", [None, 0x5A])
def test_update_leaves_exactly_the_expected_flash(target_id: int | None) -> None:
    before = flash_with_firmware(OLD_FIRMWARE, extra=b"calibration")
    before = (
        before[:TARGET_ID_ADDRESS] + b"\x33" * 16 + before[TARGET_ID_ADDRESS + 16 :]
    )
    image = FirmwareImage(firmware=FIRMWARE, target_id=target_id)
    programmer = make_programmer(before)
    write_vtx(write_link(programmer), image, lambda _address: None)
    flash = bytes(programmer.flash)
    assert flash == image.expected_flash(before)
    assert flash[: len(FIRMWARE)] == FIRMWARE
    assert flash[len(FIRMWARE) : TARGET_ID_ADDRESS].count(ERASED) == (
        TARGET_ID_ADDRESS - len(FIRMWARE)
    )
    assert flash[TARGET_ID_ADDRESS] == (ERASED if target_id is None else target_id)
    assert flash[TARGET_ID_ADDRESS + 1 : SECTOR_END].count(ERASED) == 0xFFF
    assert flash[SECTOR_END:] == before[SECTOR_END:]


def test_check_ready_refuses_a_protected_flash_and_sends_nothing_else() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    programmer.protection_bits = 0x1C
    with pytest.raises(FlashNotReadyError, match="protection"):
        check_ready(write_link(programmer))
    assert frames_sent(programmer.sent) == [READ_STATUS_FRAME]


def test_check_ready_refuses_a_busy_flash() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    programmer.busy_left = 5
    with pytest.raises(FlashNotReadyError, match="busy"):
        check_ready(write_link(programmer))


def test_busy_wait_gives_up_after_its_time_limit() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE), busy_polls=10**9)
    programmer.busy_left = 10**9
    ticks: Iterator[float] = iter(float(second) for second in range(1000))
    with pytest.raises(FlashTimeoutError):
        wait_while_busy(write_link(programmer), 5.0, clock=lambda: next(ticks))


def test_a_page_that_reads_back_wrong_stops_the_update() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    link = write_link(programmer)
    stuck = 0x123  # a bit that cannot be programmed to 0; FIRMWARE[0x123] is 0xCC
    assert FIRMWARE[stuck] & 0x01 == 0

    def write(packet: bytes) -> None:
        link.write(packet)
        if packet == CS_RELEASE:
            programmer.flash[stuck] |= 0x01

    sticky = Link(write=write, read=link.read, close=link.close, policy=link.policy)
    pages_done: list[int] = []
    with pytest.raises(VerifyError, match="0x000100"):
        write_vtx(sticky, FirmwareImage(FIRMWARE, None), pages_done.append)
    assert pages_done == [0x000000]


# --- images ---------------------------------------------------------------


def test_image_from_backup_trims_the_erased_end_and_reads_the_target_id() -> None:
    backup = bytearray(flash_with_firmware(FIRMWARE))
    assert image_from_backup(bytes(backup)) == FirmwareImage(FIRMWARE, None)
    backup[TARGET_ID_ADDRESS] = 0x5A
    assert image_from_backup(bytes(backup)) == FirmwareImage(FIRMWARE, 0x5A)


@pytest.mark.parametrize(
    ("backup", "message"),
    [
        (bytes(FLASH_SIZE - 1), "bytes"),
        (bytes((ERASED,)) * FLASH_SIZE, "firmware"),
        (flash_with_firmware(bytes(0x10000)), "firmware"),
        (
            flash_with_firmware(FIRMWARE)[: TARGET_ID_ADDRESS + 5]
            + b"\x00"
            + flash_with_firmware(FIRMWARE)[TARGET_ID_ADDRESS + 6 :],
            "not erased",
        ),
    ],
)
def test_image_from_backup_refuses_what_the_update_cannot_reproduce(
    backup: bytes, message: str
) -> None:
    with pytest.raises(ValueError, match=message):
        image_from_backup(backup)


# --- restore flow ---------------------------------------------------------


def opener(
    programmer: SimulatedProgrammer, opened: list[str]
) -> Callable[[FramePolicy], Link]:
    def open_with(policy: FramePolicy) -> Link:
        opened.append(policy.name)
        return simulated_link(programmer, policy)

    return open_with


def test_restore_writes_the_backup_back_and_saves_the_flash_first() -> None:
    backup = flash_with_firmware(FIRMWARE, extra=b"calibration")
    programmer = make_programmer(
        flash_with_firmware(OLD_FIRMWARE, extra=b"calibration")
    )
    opened: list[str] = []
    saved: list[bytes] = []

    def save(image: bytes, _chip: int) -> Path | None:
        saved.append(image)
        return None

    status = restore(
        opener(programmer, opened), backup, confirm=lambda: True, save=save
    )
    assert status == 0
    assert bytes(programmer.flash) == backup
    assert opened == [READ_ONLY_POLICY.name, VTX_WRITE_POLICY.name]
    assert saved == [flash_with_firmware(OLD_FIRMWARE, extra=b"calibration")]


def test_restore_refuses_a_backup_of_another_vtx_before_any_write_link() -> None:
    backup = flash_with_firmware(FIRMWARE, extra=b"calibration")
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE, extra=b"other"))
    opened: list[str] = []
    with pytest.raises(RestoreRefusedError, match="another VTX"):
        restore(
            opener(programmer, opened),
            backup,
            confirm=lambda: True,
            save=lambda _image, _chip: None,
        )
    assert opened == [READ_ONLY_POLICY.name]
    assert bytes(programmer.flash) == flash_with_firmware(OLD_FIRMWARE, extra=b"other")


def test_restore_writes_nothing_without_confirmation() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    opened: list[str] = []
    status = restore(
        opener(programmer, opened),
        flash_with_firmware(FIRMWARE),
        confirm=lambda: False,
        save=lambda _image, _chip: None,
    )
    assert status == 1
    assert opened == [READ_ONLY_POLICY.name]
    assert bytes(programmer.flash) == flash_with_firmware(OLD_FIRMWARE)


# --- failures (from the independent review) ---------------------------------


def test_a_stopped_guard_refuses_everything_even_chip_select_release() -> None:
    guard = OutgoingGuard(VTX_WRITE_POLICY)
    guard.stop("USBTimeoutError: timed out")
    for packet in (CS_RELEASE, set_stream_packet(0x80), WRITE_ENABLE_FRAME):
        with pytest.raises(UnsafeCommandError, match="failed USB write"):
            guard.check(packet)


def test_a_stalled_simulated_write_stops_its_link() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    link = write_link(programmer)
    chip_select, first, second, *_ = split_usb_packets(
        spi_stream_packets(page_read_frame(0), msb_first=True)
    )
    link.write(chip_select)
    link.write(first)
    with pytest.raises(ProtocolError, match="stalls"):
        link.write(second)
    with pytest.raises(UnsafeCommandError, match="failed USB write"):
        link.write(CS_RELEASE)


def test_every_write_frame_is_bracketed_by_set_stream_and_pins_stay() -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    write_vtx(write_link(programmer), FirmwareImage(FIRMWARE, 0x5A), lambda _a: None)
    sent = programmer.sent
    for index, packet in enumerate(sent):
        if packet == CS_ASSERT_PACKET:
            assert sent[index - 1] == set_stream_packet(0x81)
        if packet == CS_RELEASE:
            assert sent[index + 1] == set_stream_packet(0x80)
    assert not [packet for packet in sent if packet[0] == CMD_SET_OUTPUT]


def test_restore_refuses_a_vtx_swapped_while_confirmation_was_pending() -> None:
    backup = flash_with_firmware(FIRMWARE)
    first_vtx = make_programmer(flash_with_firmware(OLD_FIRMWARE))
    other_firmware = bytes((index * 3) & 0xFF for index in range(0x2000))
    second_vtx = make_programmer(flash_with_firmware(other_firmware))

    def open_with(policy: FramePolicy) -> Link:
        target = first_vtx if policy is READ_ONLY_POLICY else second_vtx
        return simulated_link(target, policy)

    with pytest.raises(RestoreRefusedError, match="was the VTX changed"):
        restore(open_with, backup, confirm=lambda: True, save=lambda _i, _c: None)
    assert bytes(second_vtx.flash) == flash_with_firmware(other_firmware)
    assert {frame[0] for frame in frames_sent(second_vtx.sent)} <= {0x9F, 0x03}


# On the write link: detection, the re-read of the whole flash, the status check.
FRAMES_BEFORE_ERASE = 3 + FLASH_SIZE // PAGE_SIZE + 1


@pytest.mark.parametrize("fail_at", [1, 2, 12, 20, 400, 4000])
def test_a_failure_while_writing_warns_and_stays_inside_the_update_area(
    fail_at: int, capsys: pytest.CaptureFixture[str]
) -> None:
    before = flash_with_firmware(OLD_FIRMWARE, extra=b"calibration")
    backup = flash_with_firmware(FIRMWARE, extra=b"calibration")
    programmer = make_programmer(before)

    def open_with(policy: FramePolicy) -> Link:
        link = simulated_link(programmer, policy)
        if policy is READ_ONLY_POLICY:
            return link
        frames = 0

        def write(packet: bytes) -> None:
            nonlocal frames
            link.write(packet)
            if packet == CS_RELEASE:
                frames += 1
                if frames == FRAMES_BEFORE_ERASE + fail_at:
                    msg = "simulated USB failure"
                    raise ProtocolError(msg)

        return Link(write=write, read=link.read, close=link.close, policy=policy)

    with pytest.raises(ProtocolError, match="simulated USB failure"):
        restore(open_with, backup, confirm=lambda: True, save=lambda _i, _c: None)
    assert "MAY BE INCOMPLETE" in capsys.readouterr().out
    assert bytes(programmer.flash[SECTOR_END:]) == before[SECTOR_END:]


def test_success_is_reported_before_the_link_is_closed(
    capsys: pytest.CaptureFixture[str],
) -> None:
    programmer = make_programmer(flash_with_firmware(OLD_FIRMWARE))

    def open_with(policy: FramePolicy) -> Link:
        link = simulated_link(programmer, policy)
        if policy is READ_ONLY_POLICY:
            return link

        def close() -> None:
            msg = "close failed"
            raise ProtocolError(msg)

        return Link(write=link.write, read=link.read, close=close, policy=policy)

    with pytest.raises(ProtocolError, match="close failed"):
        restore(
            open_with,
            flash_with_firmware(FIRMWARE),
            confirm=lambda: True,
            save=lambda _i, _c: None,
        )
    assert "Done: every page verified" in capsys.readouterr().out
