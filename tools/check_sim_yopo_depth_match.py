#!/opt/venv/bin/python
"""Fail fast when a simulation run mixes incompatible depth normalizations."""

import argparse
from pathlib import Path

from ruamel.yaml import YAML


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "profile",
        help="YOPO config overlay basename under YOPO/config",
    )
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[1]
    yopo_config_dir = repo_root / "YOPO" / "config"
    profile_path = yopo_config_dir / args.profile
    simulator_path = repo_root / "Simulator" / "src" / "config" / "config.yaml"

    yaml = YAML(typ="safe")
    with (yopo_config_dir / "traj_opt.yaml").open() as stream:
        yopo = yaml.load(stream)
    if profile_path.name != "traj_opt.yaml":
        with profile_path.open() as stream:
            yopo.update(yaml.load(stream) or {})
    with simulator_path.open() as stream:
        simulator = yaml.load(stream)

    yopo_max = float(yopo.get("depth_max_m", 20.0))
    simulator_max = float(simulator["camera"]["max_depth_dist"])
    if abs(yopo_max - simulator_max) > 1e-6:
        raise SystemExit(
            "Depth normalization mismatch: "
            f"YOPO {profile_path} uses depth_max_m={yopo_max}, "
            f"Simulator uses camera.max_depth_dist={simulator_max}"
        )
    print(
        "Depth normalization check: "
        f"YOPO={yopo_max:.3f} m, Simulator={simulator_max:.3f} m (matched)"
    )


if __name__ == "__main__":
    main()
