# Development

```sh
uv sync
uv run pre-commit install
```

The full check, as in CI:

```sh
uv run ruff format --check
uv run ruff check
uv run mypy
uv run lint-imports
uv run python tools/check_structure.py src/nuuops_sim
uv run pytest
```

* `ruff`: format and lint, with banned APIs for repeatable runs.
* `mypy`: strict mode.
* `lint-imports`: the layer contracts.
* `tools/check_structure.py`: structure rules, for example function names of at most 29 characters.
* `pytest`: at least 85% coverage.

CI (`.github/workflows/ci.yml`) runs these checks, builds the image, and runs the `goto-arrive` self test in the container.
