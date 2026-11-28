#!/bin/sh
set -eu

uv run --frozen --extra physics python -m sim.validation \
    --manifest validation/physics.json \
    --output runs/physics-validation
