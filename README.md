## Python Version

windows 3.10.5 32-bit

## How To Run

### Create venv

### Install package

```
.venv/Scripts/python.exe -m pip install Pillow pyserial esptool xmodem requests pyinstaller
```

### Run hdzero_programmer.py

## generate exe

```
pyinstaller ./hdzero_programmer.py --onefile
```

## Development (Linux fork)

Python 3.14 managed by [uv](https://docs.astral.sh/uv/), linting and formatting with ruff, type checking with ty.

```
uv sync       # create .venv with all dependencies
make run      # start the programmer
make check    # ruff check --fix, ruff format, ty check
```

Files inherited from upstream are listed in `extend-exclude` in `ruff.toml` and in `[tool.ty.src]` in `pyproject.toml`. They stay unchanged so upstream merges remain clean. Code we maintain must pass `make check` without `# noqa` or type-ignore comments.

## VTX on Linux (read-only for now)

`hdzero_linux/` talks to the HDZero VTX programmer (CH341, USB `1a86:5512`) through libusb. It sends the same packets as the official app's `CH341DLL.DLL`; that was checked against the DLL's disassembly. It can only read: every USB packet passes a guard that lets through the official pin states and the two SPI reads (JEDEC ID, page read) and nothing else.

One-time setup (two plain config files, no kernel module):

```
sudo install -m 0644 packaging/70-hdzero-programmer.rules /etc/udev/rules.d/
sudo install -m 0644 packaging/hdzero-programmer-blacklist.conf /etc/modprobe.d/
sudo udevadm control --reload
```

The udev rule gives the logged-in user access to the programmer. The blacklist keeps the kernel's `spi-ch341` driver off it: detaching that driver made an AMD xHCI controller hang. Reboot after installing the blacklist, or unplug the programmer first and only then run `sudo modprobe -r spi-ch341` (unloading it while it holds the programmer is the same detach).

Plug the cable into the VTX first, then the programmer into the PC (USB-A to USB-C; a C-to-C cable did not enumerate). No battery on the VTX.

```
uv run python -m hdzero_linux.vtx_backup info     # programmer only, sends nothing
uv run python -m hdzero_linux.vtx_backup detect   # official detection sequence
uv run python -m hdzero_linux.vtx_backup backup   # read the 1 MiB flash twice, save to backups/
```

Add `--dry-run` to run against the simulator and print the packets instead. Every hardware run writes a USB trace to `logs/`. After any error, unplug the programmer and plug it back in before the next try.
