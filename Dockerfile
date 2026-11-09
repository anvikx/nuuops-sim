# Layout follows the uv Docker guide, multi stage pattern:
# https://docs.astral.sh/uv/guides/integration/docker/
# Base and uv tags checked with `docker manifest inspect` on 2026-11-09 (amd64 and arm64).

FROM ghcr.io/astral-sh/uv:0.12.0 AS uv

FROM python:3.13.9-slim-bookworm AS build
COPY --from=uv /uv /usr/local/bin/uv
# Copy mode: the venv moves to another stage, so it cannot hard link into the uv cache.
# Use the image Python so the venv interpreter path matches the final stage.
ENV UV_LINK_MODE=copy UV_PYTHON_DOWNLOADS=never UV_COMPILE_BYTECODE=1
WORKDIR /app
# Dependencies first, so a source change does not reinstall them.
COPY pyproject.toml uv.lock ./
RUN uv sync --frozen --no-dev --no-install-project
COPY src ./src
# pyproject license-files: the project build fails without them.
COPY LICENSE NOTICE ./
RUN uv sync --frozen --no-dev --no-editable

FROM python:3.13.9-slim-bookworm
RUN useradd --system --create-home --uid 10001 sim
WORKDIR /app
# /app must be writable: pysocialforce opens file.log in the working directory at import.
RUN mkdir runs && chown sim /app runs
COPY --from=build /app/.venv /app/.venv
COPY profiles ./profiles
COPY maps ./maps
COPY scenarios ./scenarios
# MPLBACKEND=Agg: no display in a container, so IR-SIM must not pick an interactive backend.
ENV PATH=/app/.venv/bin:$PATH MPLBACKEND=Agg PYTHONUNBUFFERED=1
USER sim
# Run logs go to runs/<scenario>.jsonl.
VOLUME /app/runs
EXPOSE 7171
# The ARCL password comes from NUUOPS_SIM_ARCL_PASSWORD at run time. Never bake it in.
ENTRYPOINT ["nuuops-sim"]
# 0.0.0.0: the default 127.0.0.1 is the container loopback, so a published port would not
# reach the server. Pick the scenario with `docker run ... --scenario scenarios/<name>.yaml`.
CMD ["--arcl-host", "0.0.0.0", "--scenario", "scenarios/goto-arrive.yaml"]
