# Repository Guidelines

## Project Structure & Module Organization

This Python 3.10+ repository currently implements an offline compatibility probe kit for CARLA 0.9.16. The planned nuScenes web application is not implemented yet.

- `src/real2sim/`: Pydantic contracts, OpenSCENARIO export, compatibility evaluation, and bundled XSD schemas.
- `src/real2sim_carla/`: probe CLI, road capture, and CARLA/ScenarioRunner runtime integration.
- `tests/`: pytest suite; shared synthetic road fixture lives in `conftest.py`.
- `examples/road.synthetic.json`: offline example input, never runtime evidence.
- `docs/superpowers/`: design and implementation plans; `docs/implementation-status.md` records progress.
- `artifacts/`, `work/`, `build/`, and `dist/`: ignored generated outputs and local environments.

## Build, Test, and Development Commands

Run commands from the repository root in Windows CMD:

```bat
py -3.10 -m venv .venv
.venv\Scripts\python.exe -m pip install -e ".[dev]"
.venv\Scripts\python.exe -m pytest -q
.venv\Scripts\python.exe -m real2sim_carla.probe build --road examples\road.synthetic.json --output artifacts\probe-dev-01
```

These create the environment, install editable code with pytest, run offline tests, and export a schema-validated probe bundle. Use a fresh output path each time: commands reject existing outputs. Follow `README.md` for CARLA capture, run, and evaluate commands.

## Coding Style & Naming Conventions

Follow existing Python style: four-space indentation, `snake_case` modules/functions/variables, and `PascalCase` classes. Use type annotations for contracts and public interfaces. Keep CPU-side logic in `real2sim` and simulator integration in `real2sim_carla`. Preserve explicit units, coordinate conventions, finite-value validation, and schema versioning. No formatter or linter is currently configured.

## Testing Guidelines

Use pytest with `test_*.py` files and `test_*` functions. Share fixtures through `tests/conftest.py`; use `tmp_path` for generated bundles. Add regression coverage for changed validation, CLI failures, geometry, clock handling, and evidence gates. No numeric coverage threshold is configured.

Offline success does not establish runtime compatibility. Runtime evidence requires CARLA server/API 0.9.16 and unmodified ScenarioRunner tag `v0.9.16`. Preserve raw `run.json` and result artifacts; never report synthetic fixtures as a runtime pass.

## Commit & Pull Request Guidelines

The existing history uses `feat:` and `fix:` prefixes with imperative descriptions. Continue that convention. In pull requests, explain the behavior change, link relevant issues or plans, and report validation commands and results. State whether evidence is offline or from CARLA. Update status documentation when runtime gates or implementation scope change; keep generated artifacts out of commits unless deliberately included as reviewed evidence.
