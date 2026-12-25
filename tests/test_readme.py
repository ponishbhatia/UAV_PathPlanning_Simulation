"""The numbers in the README must be the ones in results/metrics.json."""
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_readme_matches_metrics():
    with open(os.path.join(ROOT, "README.md"), encoding="utf-8") as f:
        text = f.read()
    with open(os.path.join(ROOT, "results", "metrics.json")) as f:
        data = json.load(f)
    res = data["default"]["results"]
    fast, slow = res["min-time"], res["min-energy"]
    for name, m in (("Min-time", fast), ("Min-energy", slow)):
        keys = ("time", "distance", "energy_per_drone", "peak_speed", "peak_accel")
        assert f"| {name} | " + " | ".join(f"{m[k]:.2f}" for k in keys) + " |" in text

    stretched = next(r for r in data["energy_sweep"] if r["factor"] == 1.5)["stretched_min_time"]
    assert f"would give {stretched:.2f}" in text
    assert f"by {slow['time'] - fast['time']:.2f} s ({100 * (1 - fast['time'] / slow['time']):.0f}% less time)" in text
    assert f"less energy**: {100 * (1 - slow['energy_per_drone'] / fast['energy_per_drone']):.0f}% less" in text
    assert f"a further {100 * (1 - slow['energy_per_drone'] / stretched):.0f}%" in text

    traj = data["trajectories"]
    saving = [100 * (1 - b["energy_per_drone"] / a["energy_per_drone"]) for a, b in zip(traj[::2], traj[1::2])]
    assert f"uses {min(saving):.0f}% to {max(saving):.0f}% less energy" in text

    plan = {(r["letter"], r["planner"]): r for r in data["planning"]}
    for letter in "AITKW":
        cells = [plan[letter, "astar"]["reference_length"]] + \
                [plan[letter, p]["length"][0] for p in ("dijkstra", "astar", "rrtstar")]
        assert f"| {letter} | " + " | ".join(f"{c:.2f}" for c in cells) + " |" in text

    for image in re.findall(r"!\[[^\]]*\]\(([^)]+)\)", text):
        assert os.path.isfile(os.path.join(ROOT, image)), image


def test_report_is_up_to_date_and_images_exist():
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    from build_report import build
    with open(os.path.join(ROOT, "report", "REPORT.md"), encoding="utf-8") as f:
        text = f.read()
    assert text == build()
    assert not re.search(r"@[A-Z_]+@", text)
    for image in re.findall(r"!\[[^\]]*\]\(([^)]+)\)", text):
        assert os.path.isfile(os.path.join(ROOT, "report", image)), image
