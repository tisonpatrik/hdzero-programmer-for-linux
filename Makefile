.DEFAULT_GOAL := check

.PHONY: run check lint format typecheck test

run:
	uv run python hdzero_programmer.py

check: lint format typecheck test

lint:
	uv run ruff check --fix

format:
	uv run ruff format

typecheck:
	uv run ty check

test:
	uv run pytest -q
