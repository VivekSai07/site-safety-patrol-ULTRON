# Contributing

## Layout

| Path | Contents |
|---|---|
| `src/ultron/` | Main package: simulation, pipeline, perception, dashboard, protocol and label readers |
| `src/site_safety_patrol/` | Earlier text-only demo, kept as reference |
| `ros2_ws/` | B2 ROS 2 stack (odometry, SLAM, Nav2, ladder perception) — see [docs/B2_STACK_HANDOFF.md](docs/B2_STACK_HANDOFF.md) |
| `scripts/` | Launchers and tools (`robot.sh`, `dashboard.sh`, `ros_relay.py`, evaluation scripts) |
| `config/`, `scenarios/`, `launch/`, `docker/` | Runtime configuration, sim scenarios, launch files, containers |
| `tests/` | `unittest` suite (run in CI) |
| `docs/` | All documentation; [docs/index.md](docs/index.md) is the map, published to GitHub Pages |

## Before you push

```bash
pip install -e '.[sim,dashboard,autonomy,protocol]'
uvx ruff check .                                       # lint (config in pyproject.toml)
uvx ruff format .                                      # format
PYTHONPATH=src python3 -m unittest discover -s tests  # tests
```

CI runs the same three steps. Keep the safety invariants in [AGENTS.md](AGENTS.md) and the
[simulation-to-hardware policy](docs/SIM_TO_HARDWARE.md): optional intelligence never gets motion authority.

## Docs site

`pip install mkdocs-material && mkdocs serve` previews the site locally; the `Docs` workflow publishes it.
