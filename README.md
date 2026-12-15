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
