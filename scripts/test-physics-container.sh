#!/bin/sh
set -eu

uv run --frozen --extra physics python -m unittest discover -s tests -v
