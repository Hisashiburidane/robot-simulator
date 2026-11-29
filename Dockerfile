FROM python:3.11-slim-bookworm AS simulator

ENV UV_PROJECT_ENVIRONMENT=/workspace/.venv \
    UV_PYTHON_DOWNLOADS=never \
    PATH="/workspace/.venv/bin:${PATH}"

COPY --from=ghcr.io/astral-sh/uv:0.13.10 /uv /uvx /usr/local/bin/

WORKDIR /workspace
COPY pyproject.toml uv.lock ./
RUN uv sync --frozen --python /usr/local/bin/python3

COPY sim ./sim

EXPOSE 9090
CMD ["python", "-m", "sim", "--host", "0.0.0.0"]

FROM node:22-bookworm-slim AS dependencies

ENV DEBIAN_FRONTEND=noninteractive \
    UV_PROJECT_ENVIRONMENT=/workspace/.venv \
    UV_PYTHON_DOWNLOADS=never

RUN apt-get update \
    && apt-get install --no-install-recommends -y ca-certificates python3 python3-venv \
    && rm -rf /var/lib/apt/lists/*

COPY --from=ghcr.io/astral-sh/uv:0.13.10 /uv /uvx /usr/local/bin/

WORKDIR /workspace

COPY package.json pnpm-lock.yaml pnpm-workspace.yaml ./
RUN corepack enable \
    && corepack prepare pnpm@12.23.0 --activate \
    && pnpm install --frozen-lockfile

COPY pyproject.toml uv.lock ./
RUN uv sync --frozen --python /usr/bin/python3

ENV PATH="/workspace/.venv/bin:${PATH}"

FROM dependencies AS base
COPY . .

EXPOSE 5173 9090

CMD ["pnpm", "dev"]

# PyBullet's published Linux wheels are x86_64 only; build from the locked
# source distribution in a separate opt-in target on the developer's platform.
FROM dependencies AS physics

RUN apt-get update \
    && apt-get install --no-install-recommends -y build-essential python3-dev \
    && rm -rf /var/lib/apt/lists/*

RUN uv sync --frozen --extra physics --python /usr/bin/python3

COPY . .
CMD ["sh", "scripts/test-physics-container.sh"]
