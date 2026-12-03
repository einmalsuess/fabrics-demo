#!/usr/bin/env python3
"""Run one native C++ pick-and-place episode and check its evaluator report."""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

REQUIRED_PHASES = (
    "TRACK_PREGRASP", "DESCEND", "CLOSE_GRIPPER", "VERIFY_GRASP", "LIFT",
    "TRANSFER", "LOWER", "RELEASE", "RETREAT", "SUCCESS",
)


def failures(summary):
    phases = summary.get("phase_sequence", [])
    if "RESET" in phases:
        phases = phases[len(phases) - phases[::-1].index("RESET"):]
    remaining = iter(phases)
    problems = []
    if (summary.get("success") is not True or phases[-1:] != ["SUCCESS"]
            or not all(phase in remaining for phase in REQUIRED_PHASES)):
        problems.append("the last attempt did not complete all required pick-and-place phases")
    if summary.get("forbidden_collision_count") != 0:
        problems.append("forbidden collision count must be zero")
    if summary.get("missing_topics") != []:
        problems.append("required evaluator topics are missing")
    place_error = summary.get("final_place_error")
    if not isinstance(place_error, (int, float)) or not 0 <= place_error <= 0.020:
        problems.append("ground-truth final placement error must be at most 0.020 m")
    return problems


def main():
    output = Path(os.environ["FABRICS_DEMO_RUN"])
    summary_path = output / "episode.json"
    speed = float(os.environ.get("SIM_SPEED_FACTOR", "1.0"))
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError("SIM_SPEED_FACTOR must be finite and positive")
    # The scene has a 120 s simulated global deadline. Allow additional wall time for startup.
    timeout = float(os.environ.get("PICK_PLACE_TIMEOUT", str(120 / min(speed, 1.0) + 45)))
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("PICK_PLACE_TIMEOUT must be finite and positive")
    print(f"Pick-and-place evidence directory: {output}", flush=True)
    env = dict(os.environ, PHASE3_EVALUATE="true",
               PHASE3_OUTPUT_DIRECTORY=str(output), PHASE3_RUN_ID="episode")
    started = time.monotonic()
    summary = {}
    terminal = None
    with (output / "runtime.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen(
            ["bash", os.environ["AB_RUNTIME"]],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            while time.monotonic() - started < timeout and process.poll() is None:
                if summary_path.exists():
                    summary = json.loads(summary_path.read_text(encoding="utf-8"))
                    phases = summary.get("phase_sequence", [])
                    if phases and phases[-1] in {"SUCCESS", "ABORT"}:
                        terminal = phases[-1]
                        break
                time.sleep(0.25)
            exit_code = process.poll()
        finally:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    if summary_path.exists():
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
    problems = failures(summary)
    if terminal is None:
        problems.append(f"runtime exited with code {exit_code}" if exit_code is not None
                        else "wall-clock deadline expired before observing a terminal phase")
    result = {
        "passed": not problems, "problems": problems,
        "sim_speed_factor": speed, "terminal_phase": terminal,
        "wall_seconds": time.monotonic() - started,
        "phase_sequence": summary.get("phase_sequence", []),
        "last_safety_status": (summary.get("safety_status_sequence") or [None])[-1],
        "forbidden_collision_count": summary.get("forbidden_collision_count"),
        "final_place_error": summary.get("final_place_error"),
        "minimum_estimated_clearance": summary.get("minimum_estimated_clearance"),
    }
    rendered = json.dumps(result, indent=2)
    (output / "result.json").write_text(rendered + "\n", encoding="utf-8")
    print(rendered)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
