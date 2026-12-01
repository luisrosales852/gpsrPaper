"""Compare one planner option at a time on nominal paired simulation runs."""

import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

from gpsr_merger.recovery import RecoveryPolicy
from sim.benchmark import save, score
from sim.robot import LIN_SPEED
from sim.run_sim import HERE, run_once
from sim.world import World


BASELINE = {
    "holding_penalty": 1.0,
    "navigation_overhead": 2.0 * LIN_SPEED,
    "travel_exposure_only": False,
    "planner_dependencies": True,
    "planner_euclidean": False,
}
VARIANTS = {
    "full": {},
    "without-dependencies": {"planner_dependencies": False},
    "euclidean": {"planner_euclidean": True},
    "without-navigation-overhead": {"navigation_overhead": 0.0},
    "without-holding-penalty": {"holding_penalty": 0.0},
    "without-stationary-holding": {"travel_exposure_only": True},
}
LAYOUTS = [Path(HERE) / name for name in ("apartment.json", "apartment_partitioned.json")]


def evaluate(manifests, out):
    out.mkdir(parents=True, exist_ok=False)
    rows = []
    for manifest in manifests:
        corpus = json.loads(manifest.read_text())
        for apartment in LAYOUTS:
            world = World(apartment)
            for batch in corpus["batches"]:
                records = batch["records"]
                scenario = dict(name=batch["name"], origin=world.locator("start_location"),
                                commands=[record["actions"] for record in records])
                for variant, changes in VARIANTS.items():
                    settings = BASELINE | changes
                    args = SimpleNamespace(
                        apartment=apartment, width=832, height=720, fps=30,
                        speed=3.0, camera="topdown", retries=2, budget=420, fail=[],
                        no_video=True, print_tree=False,
                        recovery_policy=RecoveryPolicy.SKIP_ONLY, replan=False, **settings,
                    )
                    directory = out / manifest.stem / apartment.stem / batch["name"] / variant
                    run_once(scenario, "merged", str(directory), args)
                    trace = directory / "run.json"
                    log = json.loads(trace.read_text())
                    rows.append(dict(corpus=manifest.stem, layout=apartment.stem,
                                     batch=batch["name"], variant=variant,
                                     trace=str(trace.relative_to(out)), **score(records, log, world)))
    save(out / "results.json", {
        "settings": {v: BASELINE | changes for v, changes in VARIANTS.items()},
        "input_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                         for path in [*manifests, *LAYOUTS]},
        "rows": rows,
    })
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifests", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = evaluate(args.manifests, args.out)
    print(f"{len(rows)} runs written to {args.out}")


if __name__ == "__main__":
    main()
