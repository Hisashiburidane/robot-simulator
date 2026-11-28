#!/bin/sh
set -eu

pnpm build
uv run --frozen python -m unittest discover -s tests -v
uv run --frozen python scripts/check_roadmap.py
