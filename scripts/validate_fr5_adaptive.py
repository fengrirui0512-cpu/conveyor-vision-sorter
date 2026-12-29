"""Run matched FR5 baselines and three end-to-end ROS 2 RGB-D acceptance cases."""

import argparse
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]
FULL = ["continuous:=true", "weights:=models/fr5-varied.pt", "kalman:=true",
        "depth:=true", "dynamic:=true"]
CASES = {
    "baseline": [],
    "continuous": ["continuous:=true"],
    "varied_rgb": ["continuous:=true", "weights:=models/fr5-varied.pt", "kalman:=true", "variation:=701"],
    "combined": [*FULL, "variation:=701"],
    "faster": [*FULL, "seed:=12", "speed:=0.035", "variation:=702"],
    "static": [*FULL, "static:=true", "count:=2", "variation:=703"],
}


def summarize(data, options):
    motion = data["moveit"]
    camera = data["camera_metrics"]
    metrics = data["metrics"]
    dynamic = "dynamic:=true" in options
    passed = (data["complete"] and "error" not in data and not motion["collisions"]
              and data["warnings"] == data["missed_picks"] == data["grip_losses"] == 0
              and data["max_robot_penetration_mm"] < .5 and not data["ik_failures"]
              and metrics["sorting"]["wrong_bin"] == metrics["sorting"]["debris_picked"] == 0
              and metrics["grasp"]["lift_rate"] == 1 and motion["gate_contacts"] == 0
              and motion["replans"] == int(dynamic)
              and camera["depth"] == ("depth:=true" in options)
              and camera["kalman"] == ("kalman:=true" in options))
    return dict(passed=passed, options=options, device=camera["device"], error=data.get("error"),
                simulation_seconds=data["simulation_seconds"], sorted_per_minute=data["sorted_per_minute"],
                handoffs=data["handoffs"], correct=metrics["sorting"]["correct"],
                requested=metrics["sorting"]["requested"], wrong_bin=metrics["sorting"]["wrong_bin"],
                debris_picked=metrics["sorting"]["debris_picked"], grip_losses=data["grip_losses"],
                missed_picks=data["missed_picks"], verified_lifts=metrics["grasp"]["verified_lifts"],
                warnings=data["warnings"], replans=motion["replans"], gate_contacts=motion["gate_contacts"],
                validity_checks=motion["checks"], collisions=motion["collisions"],
                rmse_mm=metrics["perception"]["rmse_mm"], recall=metrics["perception"]["recall"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--domain", type=int, default=62)
    parser.add_argument("--output", type=Path, default=ROOT/".runtime/fr5/adaptive.json")
    args = parser.parse_args()
    result = {"scope": "Offline MuJoCo, contact grasp, ROS 2, MoveIt, simulated time. Default seed 7, speed 0.025 m/s.",
              "scenarios": {}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as tmp:
        for name, options in CASES.items():
            report = Path(tmp)/(name+".json")
            cmd = ["ros2", "launch", "ros2/moveit.launch.py", "headless:=true", "rviz:=false",
                   f"domain:={args.domain}", f"device:={args.device}", f"report:={report}", *options]
            process = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, timeout=300)
            if not report.exists() or process.returncode or "process has died" in process.stdout:
                raise RuntimeError(f"{name} launch failed\n{process.stdout[-4000:]}")
            row = summarize(json.loads(report.read_text()), options)
            result["scenarios"][name] = row
            print(name, row["passed"], row["simulation_seconds"], row["error"], flush=True)
    scenarios = result["scenarios"]
    result["cycle_reduction_percent"] = round(
        100*(1-scenarios["continuous"]["simulation_seconds"]/scenarios["baseline"]["simulation_seconds"]), 2)
    args.output.write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")
    if not all(row["passed"] for row in scenarios.values()):
        raise SystemExit("FR5 joint acceptance failed; inspect the report")


if __name__ == "__main__":
    main()
