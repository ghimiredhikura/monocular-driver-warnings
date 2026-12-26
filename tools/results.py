"""Recompute Table 2 and the warning agreement from the supplied Pi logs."""
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "results"
OPT = ROOT / "optimized"
CLIPS = {"highway": 1805, "white": 221, "yellow": 681, "challenge": 251}


def times(file, header=False):
    with file.open() as stream:
        if header:
            next(stream)
        return {Path(row[0]).name: float(row[2]) for row in csv.reader(stream)}


def states(file, count):
    with file.open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != count:
        raise ValueError(f"Unexpected frame count in {file}")
    return [tuple(int(row[key]) for key in ("lead", "lanes", "fcw", "ldw", "start"))
            for row in rows]


def main():
    initial = times(ROOT / "summary.csv", True)
    repeat = times(OPT / "repeat-reference/runs.csv")
    sequential = times(OPT / "sequential-edge-times.csv")
    queued = times(OPT / "pipeline/runs.csv")
    print("Clip          Reference   Crop/search   Queued     Gain")
    for clip, n in CLIPS.items():
        ref = 2 * n / (initial[clip] + repeat[clip])
        edge = 2 * n / (queued[clip + "-1"] + queued[clip + "-2"])
        print(f"{clip:12} {ref:10.1f} {n/sequential[clip]:12.1f} {edge:9.1f} {edge/ref:8.2f}x")
    lane_changes = 0
    for clip, n in {**CLIPS, "controlled": 175}.items():
        a = states(ROOT / f"{clip}.csv", n)
        b = states(OPT / f"pipeline/{clip}-1.csv", n)
        if a != states(OPT / f"repeat-reference/{clip}.csv", n) or b != states(OPT / f"pipeline/{clip}-2.csv", n):
            raise ValueError(f"Repeated runs differ for {clip}")
        if clip == "controlled":
            print("Departure onsets (s):", [i/25 for i, s in enumerate(b)
                                           if s[4] and (i == 0 or not b[i-1][4])])
            continue
        lane_changes += sum(x[1] != y[1] for x, y in zip(a, b))
        if clip == "highway":
            both = sum(x[2] and y[2] for x, y in zip(a, b))
            either = sum(x[2] or y[2] for x, y in zip(a, b))
            print(f"Highway FCW overlap: {both}/{either} ({100*both/either:.1f}%)")
    print(f"Lane availability differences: {lane_changes}/{sum(CLIPS.values())}")


if __name__ == "__main__":
    main()
