.DEFAULT_GOAL := check

.PHONY: run check lint format typecheck

run:
	uv run python hdzero_programmer.py

check: lint format typecheck

lint:
	uv run ruff check --fix

format:
	uv run ruff format

typecheck:
	uv run ty check
