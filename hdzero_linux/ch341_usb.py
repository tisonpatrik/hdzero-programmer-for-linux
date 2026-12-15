"""USB access to the programmer through libusb (pyusb)."""

from collections.abc import Callable
from dataclasses import dataclass

import usb.core
import usb.util

from hdzero_linux.ch341_protocol import (
    ENDPOINT_IN,
    ENDPOINT_OUT,
    INTERFACE,
    PACKET_LENGTH,
    PRODUCT_ID,
    REQUEST_READ_VERSION,
    REQUEST_TYPE_VENDOR_IN,
    VENDOR_ID,
    VERSION_LENGTH,
)
from hdzero_linux.vtx_flash import FramePolicy, Link, OutgoingGuard

TIMEOUT_MS = 1000

type Trace = Callable[[str], None]


class ProgrammerError(RuntimeError):
    """The programmer is missing, ambiguous or misbehaving."""


@dataclass(frozen=True, slots=True)
class ProgrammerInfo:
    bus: int | None
    address: int | None
    chip_version: int
    kernel_driver_bound: bool


def find_programmer() -> usb.core.Device:
    """The single connected 1a86:5512 device; refuses zero or several."""
    found = usb.core.find(find_all=True, idVendor=VENDOR_ID, idProduct=PRODUCT_ID)
    devices = list(found) if found is not None else []
    if not devices:
        msg = "HDZero programmer (USB 1a86:5512) not found"
        raise ProgrammerError(msg)
    if len(devices) > 1:
        msg = (
            "several 1a86:5512 devices are connected; leave only the HDZero programmer"
        )
        raise ProgrammerError(msg)
    device = devices[0]
    if not isinstance(device, usb.core.Device):
        msg = "pyusb returned an unexpected object for the programmer"
        raise ProgrammerError(msg)
    return device


def read_info(device: usb.core.Device) -> ProgrammerInfo:
    """Descriptor data and chip version; a control read that changes nothing."""
    version = device.ctrl_transfer(
        REQUEST_TYPE_VENDOR_IN, REQUEST_READ_VERSION, 0, 0, VERSION_LENGTH, TIMEOUT_MS
    )
    return ProgrammerInfo(
        bus=device.bus,
        address=device.address,
        chip_version=int(version[0]),
        kernel_driver_bound=bool(device.is_kernel_driver_active(INTERFACE)),
    )


def open_link(device: usb.core.Device, trace: Trace, policy: FramePolicy) -> Link:
    """Take the interface from spi-ch341 (if bound) and claim it for us.

    Every outgoing packet passes an OutgoingGuard with policy first; there is
    no way to open a link without one, and the caller has to name the policy.

    The kernel driver is not re-attached on close; unplugging the programmer
    restores the normal state.
    """
    if device.is_kernel_driver_active(INTERFACE):
        trace("detaching kernel driver spi-ch341")
        device.detach_kernel_driver(INTERFACE)
        trace("kernel driver detached")
    trace("claiming interface 0")
    usb.util.claim_interface(device, INTERFACE)
    trace(f"interface claimed, policy: {policy.name}")
    guard = OutgoingGuard(policy)

    def write(data: bytes) -> None:
        guard.check(data)
        try:
            trace(f"OUT {len(data):3d} B: {data[:12].hex(' ').upper()}")
            written = device.write(ENDPOINT_OUT, data, TIMEOUT_MS)
            trace(f"OUT done, {written} B")
        except BaseException as error:
            guard.stop(f"{type(error).__name__}: {error}")
            raise
        if written != len(data):
            msg = f"USB write sent {written} of {len(data)} bytes"
            guard.stop(msg)
            raise ProgrammerError(msg)

    def read(size: int) -> bytes:
        trace(f"IN  waiting for up to {min(size, PACKET_LENGTH)} B")
        data = bytes(device.read(ENDPOINT_IN, min(size, PACKET_LENGTH), TIMEOUT_MS))
        trace(f"IN  {len(data):3d} B: {data[:12].hex(' ').upper()}")
        return data

    def close() -> None:
        trace("releasing interface 0")
        usb.util.release_interface(device, INTERFACE)
        usb.util.dispose_resources(device)
        trace("released")

    return Link(write=write, read=read, close=close, policy=policy)
