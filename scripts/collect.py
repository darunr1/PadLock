"""Assemble one paired campaign from the six immutable Actions batches."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import shutil

from padlock.offline import SCENARIOS


def collect(source: Path, output: Path):
    output.mkdir(parents=True)
    plan = [asdict(case) for case in SCENARIOS]
    revisions = set()
    for name in ("feedback", "baseline"):
        dest = output / name
        dest.mkdir()
        (dest / "suite.json").write_text(json.dumps(plan, indent=2))
        for number in range(1, 4):
            artifact = source / f"sitl-attempts-{name}-{number}"
            plans = list(artifact.rglob("suite.json"))
            if not plans:
                print(f"Missing batch {artifact}. All five cases will fail.")
                continue
            (manifest,) = plans
            folder = manifest.parent
            if (
                json.loads(manifest.read_text()) != plan
                or int((folder / "batch.txt").read_text()) != number
            ):
                raise ValueError(f"Wrong scenario plan or batch in {folder}")
            for case in SCENARIOS[(number - 1) * 5 : number * 5]:
                trial = folder / case.name
                if not trial.is_dir():
                    continue
                if (trial / "attempt.json").is_file():
                    revisions.add(
                        json.loads((trial / "attempt.json").read_text())["revision"]
                    )
                # Keep the full PX4 and MAVLink captures in the batch artifact.
                shutil.copytree(
                    trial,
                    dest / case.name,
                    ignore=shutil.ignore_patterns("*.ulg", "*.tlog", "*.tlog.raw"),
                )
            shutil.copyfile(folder / "packages.txt", dest / f"packages-{number}.txt")
    if len(revisions) > 1:
        raise ValueError("Cannot pair attempts across source revisions")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    collect(args.source, args.output)
