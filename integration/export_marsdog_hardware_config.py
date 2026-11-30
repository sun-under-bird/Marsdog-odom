#!/usr/bin/env python3
"""Export nominal geometry on a development PC; the robot does not need MuJoCo."""
import argparse
from pathlib import Path

import yaml
from marsdog_model import DEFAULT_SDK, estimator_geometry, load_sdk
from marsdog_urdf import DEFAULT_URDF, inspect_urdf


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk", type=Path, default=DEFAULT_SDK)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    _, _, model, names, _, _, _ = load_sdk(args.sdk, args.urdf)
    repo = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((repo / "config/marsdog_sim.yaml").read_text())
    params = config["fusion_estimator_node"]["ros__parameters"]
    params.update(estimator_geometry(model, names), use_sim_time=False)
    config["marsdog_lowstate_bridge"] = {"ros__parameters": dict(
        use_sim_time=False, joint_names=list(names),
        torque_scale=[1.]*14, torque_offset_nm=[0.]*14,
        poll_hz=1000., max_age_s=.05, max_skew_s=.03, max_gap_s=.1,
        input_timeout_s=1., startup_timeout_s=20., max_transport_lag_s=.2,
        publish_raw=False)}
    metadata = inspect_urdf(args.urdf)
    header = ("# NOMINAL STARTING CONFIGURATION: validate against the physical robot.\n"
              f"# Geometry source: {args.urdf.name}; SHA256: {metadata['sha256']}\n"
              "# Body mass, IMU position, spherical foot radii and torque conversion need hardware calibration.\n"
              "# Torque formula: joint_effort = torque_scale * tau_driver_nm + torque_offset_nm.\n"
              "# Do not repeat SDK joint polarity or sensor-to-body axis conversion.\n")
    with args.output.open("x") as stream:
        stream.write(header + yaml.safe_dump(config, sort_keys=False))
    print(f"Wrote {args.output}; nominal mass {params['robot_mass_kg']:.6f} kg")


if __name__ == "__main__":
    main()
