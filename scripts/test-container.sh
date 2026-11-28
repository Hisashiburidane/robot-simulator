#!/bin/sh
set -eu

uv run --frozen python -m sim.validation \
    --manifest validation/container.json \
    --output runs/validation
