# GPSR experiment results

Workstation run on 2026-11-27. The paper and Home2 planners each passed 64 scenarios and 86 tests. Across the checked-in and held-out nominal batches, merging completed the same goals and returned on time in every pairing with issued order. The scripted recovery fixtures show the extra goal and the cost of a revisit. The parked Orin passed the targeted correctness and adapter checks. It produced idle and speech-active planner timings and live HRI location lookup timings. The full perception workload, live navigation queries and physical outcomes are pending.

## Workstation and revisions

| Input | Revision or environment |
|---|---|
| gpsrPaper `finalRevisions` | `626dd26437421bde966bbec7a3542fc9e7ce8a30` |
| Home2 `gpsrPaper` | `c5728e606504dd80ee4673756fc9e1b9b7124e39` |
| Historical Home2 | `92800e8a2a82f67d296cc4b1c6a0c87106ad2e5c` |
| CommandGenerator | `fa8b9adf52c876042b81b7dbfd0e50fc00ef5cc6` |
| Workstation | macOS 27.2.1 arm64, Python 3.14.7, MuJoCo 3.13.0, pytest 9.1.1, py_trees 2.2.3 |

The paper checkout had a pre-existing change to `experiments.md`. The local evidence bundle records the diff. The Home2 working tree was clean. The simulation used the paper checkout and the port tests imported Home2 source modules.

## Planner and executor checks

| Check | Result |
|---|---|
| Declarative scenarios | 64/64 on the paper planner and 64/64 on the Home2 port |
| Full paper pytest suite | 86 passed with each implementation |
| Explicit ordering, dependency and objective subset | 44 passed with the Home2 port |
| Targeted comparisons with action IDs | All 5 Home2 traces met their stated conditions |
| ROS-facing adapter | 9 passed with doubles in each of the workstation and parked Orin ROS 2 Jazzy environments |

The targeted traces save both historical and port plans, including original command and action indices. Home2 preserves Angel’s attention, drives back to the chairs, orders the counter pick before the room count, inserts the named-start drive, and keeps the competing pick after the final release in the gripper fixture. The historical planner accepts coordinates and origin. The port also used room resolution and the named start where specified. The gripper comparison changed the fixture’s start and first-pick coordinate to `[20, 0]` to exercise the ordering with the cup command first. Both implementations kept the second pick after release at that coordinate. [Indexed planner traces](results/planner-regressions.json)

### Public planner latency on the workstation

Each cell is median / p95 in milliseconds from 100 warmed public `merge()` calls. Both processes used the same saved coordinates and origin with the planner defaults. The loop used a monotonic clock and ran after the simulation jobs. These measurements characterize this workstation run.

| Batch | Segments | Historical median / p95 (ms) | Home2 median / p95 (ms) | Fallbacks historical / Home2 |
|---|---:|---:|---:|---:|
| batch-0000 | 5 | 0.041 / 0.045 | 0.069 / 0.071 | 0 / 0 |
| batch-0001 | 5 | 0.045 / 0.046 | 0.078 / 0.079 | 0 / 0 |
| batch-0002 | 5 | 0.044 / 0.045 | 0.094 / 0.095 | 0 / 0 |
| batch-0003 | 5 | 0.046 / 0.046 | 0.087 / 0.088 | 0 / 0 |
| batch-0004 | 5 | 0.044 / 0.047 | 0.089 / 0.090 | 0 / 0 |
| batch-0005 | 5 | 0.046 / 0.047 | 0.089 / 0.090 | 0 / 0 |
| batch-0006 | 5 | 0.045 / 0.045 | 0.095 / 0.096 | 0 / 0 |
| batch-0007 | 5 | 0.045 / 0.046 | 0.088 / 0.089 | 0 / 0 |
| stress-3x4 | 12 | 3.201 / 4.634 | 0.527 / 0.531 | 0 / 0 |

### Parked Orin correctness and idle latency

On 2026-11-27 the pinned Home2 source passed **64/64 scenarios and 44/44 targeted tests** on an NVIDIA Jetson AGX Orin Developer Kit running Ubuntu 24.04.4, Jetson Linux L4T 39.2.1, Python 3.12.3 and MAXN power mode. The host reported the L4T version and had no JetPack metapackage installed. RouDi was the only active container. The archived test inputs used the same revisions listed above and ran from a temporary directory.

Each cell gives median / p95 in milliseconds for 100 warmed public `merge()` calls in a separate process per planner. Both processes used identical parsed triples, fixed coordinates and origin, and default planner settings. The direct comparison uses options accepted by both revisions.

| Batch | Segments | Historical median / p95 (ms) | Home2 median / p95 (ms) | Fallbacks historical / Home2 |
|---|---:|---:|---:|---:|
| batch-0000 | 5 | 0.124 / 0.132 | 0.223 / 0.246 | 0 / 0 |
| batch-0001 | 5 | 0.127 / 0.130 | 0.247 / 0.259 | 0 / 0 |
| batch-0002 | 5 | 0.122 / 0.126 | 0.295 / 0.308 | 0 / 0 |
| batch-0003 | 5 | 0.128 / 0.130 | 0.268 / 0.282 | 0 / 0 |
| batch-0004 | 5 | 0.123 / 0.126 | 0.275 / 0.296 | 0 / 0 |
| batch-0005 | 5 | 0.127 / 0.129 | 0.274 / 0.288 | 0 / 0 |
| batch-0006 | 5 | 0.124 / 0.126 | 0.296 / 0.308 | 0 / 0 |
| batch-0007 | 5 | 0.126 / 0.128 | 0.272 / 0.285 | 0 / 0 |
| stress-3x4 | 12 | 9.278 / 13.632 | 1.757 / 1.770 | 0 / 0 |

The port had higher latency on the five-segment batches, where its p95 ranged from 0.246 to 0.308 ms. On the 12-segment stress case, median latency decreased from 9.278 to 1.757 ms. The following sections document the adapter validation and speech-active run. The full speech and perception workload and live Nav2 timing remain pending.

The local archive at `out/experiments/2026-11-27-orin/` contains the raw samples, test output, revision and input hashes, and workload and power-mode evidence.

### ROS adapter validation

The Home2 adapter passed **9/9 tests** with doubles in the published integration image on the workstation. The isolated container ran ROS 2 Jazzy on Linux amd64, Python 3.12.3, BAML 0.86.1 and py_trees 2.2.3. It regenerated BAML types and built the pinned `frida_constants`, `frida_interfaces` and `task_manager` packages. The imported merger came from the temporary install overlay and its SHA-256 matched the pinned source. Test and build logs are under `out/experiments/2026-11-27-local-ros-adapter/`.

After SSH access was restored, the same pinned source passed all nine adapter tests in an isolated aarch64 ROS 2 Jazzy container on the parked Orin. The installed planner in that container matched the archived source byte for byte. The shared integration container was stopped and mounted the `feature/test-confirm-gspr-2` checkout at `345c7805`. Its installed planner symlink resolved through that mount to a source file whose SHA-256 matched the historical planner at `92800e8a2`. The tested GPSR build therefore still needs to be deployed for the live trials. RouDi was the only active robot container at the start of the test. Native test logs and the read-only deployment fingerprints are under `out/experiments/2026-11-27-orin-adapter/`.

### Parked Orin with GPSR speech services

The dedicated `~/dev/gpsr` checkout at `c5728e606` was built on the Orin. A ROS client sourced its install overlay and verified the imported merger against the archived source. The GPSR-profile speech and embeddings services ran with the active Wi-Fi DDS interface selected in the HRI container. Speech-to-text, text-to-speech, database and language model backends were running during the benchmark. The audio and language services were available during the timed planner calls.

The ZED driver exited after a camera detection timeout and the host USB inventory listed no Stereolabs device. The cached vision container had ROS Humble and lacked a built GPSR vision overlay. The navigation map and path services were absent. These measurements describe a speech-services workload.

The fixed-coordinate public calls used the same eight batches and stress case, default settings, separate processes, and 100 warmed samples per batch as the idle timing. Each cell gives median / p95 in milliseconds. All 1,800 calls used the solver.

| Batch | Segments | Historical median / p95 (ms) | Home2 median / p95 (ms) |
|---|---:|---:|---:|
| batch-0000 | 5 | 0.123 / 0.132 | 0.224 / 0.250 |
| batch-0001 | 5 | 0.126 / 0.130 | 0.248 / 0.261 |
| batch-0002 | 5 | 0.122 / 0.125 | 0.298 / 0.324 |
| batch-0003 | 5 | 0.127 / 0.131 | 0.269 / 0.285 |
| batch-0004 | 5 | 0.123 / 0.127 | 0.275 / 0.297 |
| batch-0005 | 5 | 0.126 / 0.131 | 0.276 / 0.294 |
| batch-0006 | 5 | 0.124 / 0.127 | 0.297 / 0.314 |
| batch-0007 | 5 | 0.125 / 0.128 | 0.275 / 0.291 |
| stress-3x4 | 12 | 9.242 / 14.612 | 1.766 / 1.802 |

The live HRI location service was measured separately using five fixed queries, with one warm-up and ten timed requests each. Timings cover the ROS request and the top-ranked lookup result. The navigation map and path services were unavailable, so converting the results to verified map coordinates remains pending.

| Query | Returned area / subarea | Results | Median (ms) | p95 (ms) |
|---|---|---:|---:|---:|
| kitchen | `kitchen` | 10/10 | 24.3 | 27.5 |
| living room | `living_room` | 10/10 | 22.2 | 22.7 |
| bedroom | `bedroom` | 10/10 | 22.2 | 22.8 |
| laundry | `kitchen/dishwasher` | 10/10 | 22.4 | 23.3 |
| start location | `start_area` | 10/10 | 22.5 | 23.0 |

The `laundry` query returned `kitchen/dishwasher`. The lookup results provide candidate location labels and must be checked against the arena map for semantic accuracy. The per-call samples, ROS readiness and device status are under `out/experiments/2026-11-27-orin-speech-workload/`.

## Deterministic recovery

Elapsed time and distance include return or the part driven by the deadline. Each policy started from the same merged plan. Cells show solved goals / partial units / seconds / metres. The insufficient-time trial began with 300 s already consumed.

| Fixture | Sequential fallback | Skip-only | Skip-and-defer |
|---|---|---|---|
| nominal | 3 / 0.0 / 102.0 / 33.2 | 3 / 0.0 / 102.0 / 33.2 | 3 / 0.0 / 102.0 / 33.2 |
| transient-information | 3 / 0.0 / 102.5 / 33.2 | 3 / 0.0 / 102.5 / 33.2 | 3 / 0.0 / 102.5 / 33.2 |
| deferred-target | 3 / 0.0 / 145.9 / 54.3 | 2 / 0.0 / 100.8 / 33.2 | 3 / 0.0 / 134.7 / 45.3 |
| persistent-information | 2 / 0.0 / 125.5 / 45.4 | 2 / 0.0 / 100.8 / 33.2 | 2 / 0.0 / 132.9 / 45.3 |
| failed-pick-shared-navigation | 2 / 0.0 / 83.9 / 28.3 | 2 / 0.0 / 76.3 / 25.4 | 2 / 0.0 / 76.3 / 25.4 |
| failed-release | 1 / 0.5 / 44.9 / 13.0 | 1 / 0.5 / 43.7 / 13.0 | 1 / 0.5 / 43.7 / 13.0 |
| insufficient-time | 2 / 0.5 / 420.0 / 43.4 (return incomplete) | 2 / 0.0 / 400.8 / 33.2 | 2 / 0.0 / 400.8 / 33.2 |

The nominal issued-order run solved 3/3 with return in 122.8 s and 44.9 m. The nominal merged run saved 20.8 s and 11.6 m.

Skip-and-defer recovered one goal in the deferred-target fixture. It used 34.0 s and 12.1 m more than skip-only and finished 11.2 s sooner than fallback. The persistent fault added 32.2 s over skip-only for zero additional goals. After a failed pick, both local policies retained the drive needed by the surviving command. After a failed release, the trace retained the held book and blocked a new pick.

Two extra fixtures were replayed under each policy. With three injected failures on the first navigation action, every policy solved 2/3 and returned. Enabling residual replanning reproduced the same displayed fixture outcomes. In the report fixture, each policy reported one cup in the kitchen and zero at the bookshelf. That fixture exercises command-scoped history. A paired replay of the historical shared-history system still needs the historical HRI stack or a verified replay adapter.

## Paired simulation

The main sweep used eight checked-in batches and 16 fresh batches across the open and partitioned apartments, with five draws per batch and layout at each failure rate. Each policy used the same keyed per-attempt draws within a batch, layout and repeat. The independent evaluation unit is the base batch. Repeats and layouts supply repeated observations within each batch. Ordering policies share skip-only recovery. Recovery variants start with the same merged plan.

The fresh manifest uses CommandGenerator seed `20261127` and four supported goal families (count and report, escort, placement, named handover). All 16 triples were unique and their base utterance sets were disjoint from the eight checked-in sets. The generator harness directly selects those four families. It did not sample or count rejected families. It uses the deterministic grammar adapter and original English utterances. [Held-out simulation manifest](results/held-out-manifest.json)

![Mean modeled goals and on-time returns by per-attempt failure rate, dataset and policy](results/paired-failure-rates.svg)

### Checked-in simulation

2,240 method runs. Each rate–method row has 80 runs. Time, distance, and occupied-gripper time are run means. Violations count audited gripper and report-provenance events. Partial units count half a unit per verified intermediate goal of an unfinished command.

| Fault rate | Method | Solved | Returned | Partial units | Time (s) | Distance (m) | Holding (s) | Violations |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 0% | One-by-one | 240/240 | 80/80 | 0.0 | 129.3 | 46.9 | 17.6 | 0 |
| 0% | Issued order | 240/240 | 80/80 | 0.0 | 114.3 | 40.7 | 17.6 | 0 |
| 0% | Nearest eligible | 240/240 | 80/80 | 0.0 | 110.2 | 39.0 | 27.0 | 0 |
| 0% | Merged, skip-only | 240/240 | 80/80 | 0.0 | 104.6 | 36.2 | 30.4 | 0 |
| 0% | Merged, fallback | 240/240 | 80/80 | 0.0 | 104.6 | 36.2 | 30.4 | 0 |
| 0% | Merged, skip-and-defer | 240/240 | 80/80 | 0.0 | 104.6 | 36.2 | 30.4 | 0 |
| 0% | Merged, defer + replanning | 240/240 | 80/80 | 0.0 | 104.6 | 36.2 | 30.4 | 0 |
| 10% | One-by-one | 208/240 | 80/80 | 9.5 | 125.3 | 45.2 | 19.6 | 0 |
| 10% | Issued order | 208/240 | 80/80 | 9.5 | 111.4 | 39.5 | 19.0 | 0 |
| 10% | Nearest eligible | 208/240 | 80/80 | 9.5 | 107.0 | 37.7 | 24.7 | 0 |
| 10% | Merged, skip-only | 207/240 | 80/80 | 9.5 | 102.1 | 35.2 | 29.8 | 0 |
| 10% | Merged, fallback | 232/240 | 80/80 | 3.0 | 104.5 | 35.8 | 31.3 | 0 |
| 10% | Merged, skip-and-defer | 207/240 | 80/80 | 9.5 | 102.1 | 35.2 | 29.8 | 0 |
| 10% | Merged, defer + replanning | 204/240 | 80/80 | 10.5 | 100.5 | 34.6 | 28.1 | 0 |
| 20% | One-by-one | 167/240 | 80/80 | 22.5 | 120.3 | 43.4 | 22.9 | 0 |
| 20% | Issued order | 167/240 | 80/80 | 21.5 | 106.6 | 37.9 | 18.9 | 0 |
| 20% | Nearest eligible | 171/240 | 80/80 | 21.0 | 104.6 | 37.0 | 24.6 | 0 |
| 20% | Merged, skip-only | 166/240 | 80/80 | 22.0 | 98.0 | 33.9 | 29.0 | 0 |
| 20% | Merged, fallback | 198/240 | 80/80 | 13.0 | 100.3 | 34.3 | 32.7 | 0 |
| 20% | Merged, skip-and-defer | 166/240 | 80/80 | 22.0 | 98.0 | 33.9 | 29.0 | 0 |
| 20% | Merged, defer + replanning | 159/240 | 80/80 | 23.0 | 95.3 | 33.1 | 26.3 | 0 |
| 40% | One-by-one | 83/240 | 80/80 | 33.5 | 92.0 | 33.1 | 12.2 | 0 |
| 40% | Issued order | 80/240 | 80/80 | 35.0 | 83.9 | 29.9 | 11.0 | 0 |
| 40% | Nearest eligible | 82/240 | 80/80 | 33.5 | 79.9 | 28.4 | 11.5 | 0 |
| 40% | Merged, skip-only | 83/240 | 80/80 | 34.5 | 81.7 | 29.0 | 18.8 | 0 |
| 40% | Merged, fallback | 94/240 | 80/80 | 30.5 | 79.3 | 27.8 | 23.6 | 0 |
| 40% | Merged, skip-and-defer | 84/240 | 80/80 | 36.0 | 82.4 | 29.1 | 19.0 | 0 |
| 40% | Merged, defer + replanning | 76/240 | 80/80 | 35.0 | 76.1 | 26.6 | 16.9 | 0 |

Nominal merged versus issued order saved a mean of 9.7 s and 4.5 m per batch. Across the 8 batch averages, savings ranged from 0.0 to 21.5 s and 0.0 to 9.5 m at the reported precision.

The paired differences below average the within-batch deltas over layouts and repeats first. Positive time and distance differences mean the first policy used more. The runs with failures include all observed outcomes.

| Fault rate | First policy versus second | Batches | Δ goals | Δ seconds | Δ metres |
|---|---|---:|---:|---:|---:|
| 0% | Merged, skip-only vs. Issued order | 8 | +0.00 | -9.7 | -4.5 |
| 0% | Merged, skip-and-defer vs. Merged, skip-only | 8 | +0.00 | +0.0 | +0.0 |
| 0% | Merged, defer + replanning vs. Merged, skip-and-defer | 8 | +0.00 | +0.0 | +0.0 |
| 0% | Merged, fallback vs. Merged, skip-and-defer | 8 | +0.00 | +0.0 | +0.0 |
| 10% | Merged, skip-only vs. Issued order | 8 | -0.01 | -9.4 | -4.3 |
| 10% | Merged, skip-and-defer vs. Merged, skip-only | 8 | +0.00 | +0.0 | +0.0 |
| 10% | Merged, defer + replanning vs. Merged, skip-and-defer | 8 | -0.04 | -1.5 | -0.6 |
| 10% | Merged, fallback vs. Merged, skip-and-defer | 8 | +0.31 | +2.4 | +0.6 |
| 20% | Merged, skip-only vs. Issued order | 8 | -0.01 | -8.6 | -4.0 |
| 20% | Merged, skip-and-defer vs. Merged, skip-only | 8 | +0.00 | +0.0 | +0.0 |
| 20% | Merged, defer + replanning vs. Merged, skip-and-defer | 8 | -0.09 | -2.7 | -0.8 |
| 20% | Merged, fallback vs. Merged, skip-and-defer | 8 | +0.40 | +2.3 | +0.4 |
| 40% | Merged, skip-only vs. Issued order | 8 | +0.04 | -2.2 | -1.0 |
| 40% | Merged, skip-and-defer vs. Merged, skip-only | 8 | +0.01 | +0.7 | +0.1 |
| 40% | Merged, defer + replanning vs. Merged, skip-and-defer | 8 | -0.10 | -6.4 | -2.5 |
| 40% | Merged, fallback vs. Merged, skip-and-defer | 8 | +0.12 | -3.1 | -1.3 |

### Held-out simulation

4,480 method runs. Each rate–method row has 160 runs. Time, distance, and occupied-gripper time are run means. Violations count audited gripper and report-provenance events. Partial units count half a unit per verified intermediate goal of an unfinished command.

| Fault rate | Method | Solved | Returned | Partial units | Time (s) | Distance (m) | Holding (s) | Violations |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 0% | One-by-one | 480/480 | 160/160 | 0.0 | 133.3 | 49.2 | 18.4 | 0 |
| 0% | Issued order | 480/480 | 160/160 | 0.0 | 119.6 | 43.7 | 18.4 | 0 |
| 0% | Nearest eligible | 480/480 | 160/160 | 0.0 | 107.9 | 38.1 | 28.5 | 0 |
| 0% | Merged, skip-only | 480/480 | 160/160 | 0.0 | 102.8 | 35.5 | 26.8 | 0 |
| 0% | Merged, fallback | 480/480 | 160/160 | 0.0 | 102.8 | 35.5 | 26.8 | 0 |
| 0% | Merged, skip-and-defer | 480/480 | 160/160 | 0.0 | 102.8 | 35.5 | 26.8 | 0 |
| 0% | Merged, defer + replanning | 480/480 | 160/160 | 0.0 | 102.8 | 35.5 | 26.8 | 0 |
| 10% | One-by-one | 416/480 | 160/160 | 20.5 | 129.1 | 47.6 | 22.9 | 0 |
| 10% | Issued order | 416/480 | 160/160 | 20.5 | 114.6 | 41.7 | 21.5 | 0 |
| 10% | Nearest eligible | 412/480 | 160/160 | 21.5 | 103.8 | 36.7 | 27.8 | 0 |
| 10% | Merged, skip-only | 413/480 | 160/160 | 21.5 | 99.5 | 34.4 | 26.3 | 0 |
| 10% | Merged, fallback | 467/480 | 160/160 | 3.5 | 103.2 | 35.5 | 27.2 | 0 |
| 10% | Merged, skip-and-defer | 414/480 | 160/160 | 21.5 | 99.5 | 34.4 | 26.3 | 0 |
| 10% | Merged, defer + replanning | 401/480 | 160/160 | 23.0 | 96.8 | 33.5 | 25.9 | 0 |
| 20% | One-by-one | 332/480 | 160/160 | 43.5 | 122.6 | 45.1 | 23.9 | 0 |
| 20% | Issued order | 331/480 | 160/160 | 42.0 | 106.1 | 38.4 | 21.6 | 0 |
| 20% | Nearest eligible | 326/480 | 160/160 | 43.5 | 97.2 | 34.4 | 25.1 | 0 |
| 20% | Merged, skip-only | 332/480 | 160/160 | 43.0 | 94.2 | 32.7 | 24.9 | 0 |
| 20% | Merged, fallback | 400/480 | 160/160 | 23.5 | 98.7 | 33.8 | 26.5 | 0 |
| 20% | Merged, skip-and-defer | 332/480 | 160/160 | 44.0 | 94.3 | 32.7 | 25.0 | 0 |
| 20% | Merged, defer + replanning | 313/480 | 160/160 | 45.5 | 90.1 | 31.1 | 24.1 | 0 |
| 40% | One-by-one | 179/480 | 160/160 | 69.0 | 101.8 | 37.1 | 29.0 | 0 |
| 40% | Issued order | 183/480 | 160/160 | 70.0 | 89.4 | 32.1 | 26.9 | 0 |
| 40% | Nearest eligible | 186/480 | 160/160 | 70.5 | 83.1 | 29.2 | 23.0 | 0 |
| 40% | Merged, skip-only | 180/480 | 160/160 | 74.0 | 81.0 | 28.1 | 24.6 | 0 |
| 40% | Merged, fallback | 212/480 | 160/160 | 64.0 | 81.2 | 27.8 | 24.7 | 0 |
| 40% | Merged, skip-and-defer | 181/480 | 160/160 | 76.0 | 81.7 | 28.3 | 24.6 | 0 |
| 40% | Merged, defer + replanning | 155/480 | 160/160 | 76.5 | 73.8 | 25.5 | 20.8 | 0 |

Nominal merged versus issued order saved a mean of 16.9 s and 8.2 m per batch. Across the 16 batch averages, savings ranged from -13.7 to 47.8 s and -5.9 to 22.4 m.

The paired differences below average the within-batch deltas over layouts and repeats first. Positive time and distance differences mean the first policy used more. The runs with failures include all observed outcomes.

| Fault rate | First policy versus second | Batches | Δ goals | Δ seconds | Δ metres |
|---|---|---:|---:|---:|---:|
| 0% | Merged, skip-only vs. Issued order | 16 | +0.00 | -16.9 | -8.2 |
| 0% | Merged, skip-and-defer vs. Merged, skip-only | 16 | +0.00 | +0.0 | +0.0 |
| 0% | Merged, defer + replanning vs. Merged, skip-and-defer | 16 | +0.00 | +0.0 | +0.0 |
| 0% | Merged, fallback vs. Merged, skip-and-defer | 16 | +0.00 | +0.0 | +0.0 |
| 10% | Merged, skip-only vs. Issued order | 16 | -0.02 | -15.1 | -7.3 |
| 10% | Merged, skip-and-defer vs. Merged, skip-only | 16 | +0.01 | +0.0 | +0.0 |
| 10% | Merged, defer + replanning vs. Merged, skip-and-defer | 16 | -0.08 | -2.6 | -0.9 |
| 10% | Merged, fallback vs. Merged, skip-and-defer | 16 | +0.33 | +3.7 | +1.1 |
| 20% | Merged, skip-only vs. Issued order | 16 | +0.01 | -11.9 | -5.7 |
| 20% | Merged, skip-and-defer vs. Merged, skip-only | 16 | +0.00 | +0.1 | +0.0 |
| 20% | Merged, defer + replanning vs. Merged, skip-and-defer | 16 | -0.12 | -4.3 | -1.6 |
| 20% | Merged, fallback vs. Merged, skip-and-defer | 16 | +0.42 | +4.4 | +1.1 |
| 40% | Merged, skip-only vs. Issued order | 16 | -0.02 | -8.4 | -4.0 |
| 40% | Merged, skip-and-defer vs. Merged, skip-only | 16 | +0.01 | +0.7 | +0.2 |
| 40% | Merged, defer + replanning vs. Merged, skip-and-defer | 16 | -0.16 | -8.0 | -2.9 |
| 40% | Merged, fallback vs. Merged, skip-and-defer | 16 | +0.19 | -0.6 | -0.5 |

Nominal merging increased mean occupied-gripper time from 17.6 to 30.4 s in the checked-in set and from 18.4 to 26.8 s in the held-out set. Across both sets, sequential fallback solved more goals than skip-and-defer at each nonzero fault rate. All policies returned on time in this sweep. The deadline-limited fixture above exercised the incomplete return.

For the nominal held-out comparison, resampling the 16 base batches 10,000 times with seed 20261127 gave 95% percentile intervals of 9.0–24.7 s saved and 4.7–11.7 m saved. The corresponding interval for additional occupied-gripper time was 3.5–14.9 s. Each sampled batch retained both layouts and all five repeats.

### Interleaving and holding cost

The fixed-bit experiment completed 640 method runs across the eight checked-in batches and two layouts. Required interleaving planned shorter travel than the best whole-command order in 8/16 batch–layout pairs. Its planned distance difference ranged from -10.1 to +5.4 m. All four policies used skip-only recovery.

| Injected fault rate | Unrestricted goals | Issued-order goals | Whole-command goals | Required-interleaving goals |
|---|---:|---:|---:|---:|
| 0% | 240/240 | 240/240 | 240/240 | 240/240 |
| 20% | 166/240 | 167/240 | 167/240 | 170/240 |

The planning-only holding sweep should be read in metres. From λ=0 to λ=2, mean planned travel rose from 18.76 to 19.47 m and mean planned carried travel fell from 7.85 to 6.30 m across 1,000 synthetic batches containing a pick. The alternate residual-planning policy is reported separately in the recovery and simulation summaries.

### Single-factor ablations

The nominal pilot used all eight checked-in and 16 held-out batches in both layouts, for 48 runs per variant and 288 in total. Each variant changed one planner option. All runs shared the same world state, obstacle-aware execution router, skill model, skip-only recovery, and 420 s budget. The full planner used a holding penalty of λ=1 and 1.1 m of navigation overhead, equivalent to 2 s at the simulator speed of 0.55 m/s. These were fixed pilot settings. Stationary skills still ran at the same duration when their exposure term was removed from the planner objective.

| Corpus | Planner variant | Goals | Returned | Mean time (s) | Mean distance (m) | Mean holding (s) |
|---|---|---:|---:|---:|---:|---:|
| Checked-in | Full | 48/48 | 16/16 | 107.1 | 37.5 | 18.9 |
| Checked-in | Without dependencies | 48/48 | 16/16 | 105.1 | 36.4 | 19.2 |
| Checked-in | Euclidean planner distance | 48/48 | 16/16 | 105.6 | 36.8 | 19.4 |
| Checked-in | Zero navigation overhead | 48/48 | 16/16 | 107.3 | 37.6 | 18.5 |
| Checked-in | Zero holding penalty | 48/48 | 16/16 | 104.6 | 36.2 | 30.4 |
| Checked-in | Without stationary holding cost | 48/48 | 16/16 | 107.1 | 37.4 | 19.4 |
| Held-out | Full | 96/96 | 32/32 | 103.2 | 35.8 | 21.1 |
| Held-out | Without dependencies | 94/96 | 32/32 | 99.7 | 34.3 | 20.8 |
| Held-out | Euclidean planner distance | 96/96 | 32/32 | 103.2 | 35.8 | 21.4 |
| Held-out | Zero navigation overhead | 96/96 | 32/32 | 103.2 | 35.8 | 21.1 |
| Held-out | Zero holding penalty | 96/96 | 32/32 | 102.8 | 35.5 | 26.8 |
| Held-out | Without stationary holding cost | 96/96 | 32/32 | 103.0 | 35.6 | 22.8 |

Turning off dependencies produced the same wrong plate-count answer in both layouts for held-out `batch-0003`. The simulator recorded a successful count and report of one plate. The issue-order goal expected zero after the earlier pick. This affected one distinct batch. The gripper and report-provenance audits counted zero violations across the run. The independent goal check detected the two incorrect answers.

Escort exit location and gripper-capacity ablations still require dedicated offline planner variants.

Reproduce from the paper checkout with its simulation environment.

```sh
python -m sim.ablations scenarios/benchmark_2027.json results/held-out-manifest.json --out out/reproduce/ablations
```

The local evidence under `out/experiments/2026-11-27-ablations/` contains per-run results and event traces.

## Optional model comparisons

The two-job endgame fixture passed exhaustive enumeration at every remaining-second budget from 0 to 45 with 1 s and 5 s bins. At 25 s, both resolutions chose report and return in 14 modeled seconds. Delivery and return take 27 s. The earliest budget for both jobs is 36 s with 1 s bins and 40 s with 5 s bins.

The stochastic comparison used eight batches per layout and four rates. Each entry gives mean / maximum expected cost gap in seconds-equivalent units, with a reward of 120 units per goal. The oracle evaluates the specified abstract transition and reward model.

| Fault rate | Open layout gap | Partitioned layout gap |
|---|---:|---:|
| 0% | 0.000 / 0.000 | 0.000 / 0.000 |
| 10% | 0.000 / 0.000 | 0.000 / 0.000 |
| 20% | 0.020 / 0.160 | 0.000 / 0.000 |
| 40% | 0.563 / 2.456 | 0.355 / 2.363 |

For open-layout batch `batch-0004` at 20%, the exact policy starts with source command 1 and replanning starts with source command 2 (zero-based). The expected cost gap is 0.160 s-equivalent.

## RoboCup GPSR edge cases

Both planners passed the added location, action-order, and gripper invariants over 72 valid triples. Seven planner and live-adapter counterexamples reproduced, including alias-dependent counts, open-ended follows, and invalid third-command intake. The report records the rules checked, expected failures and reproduction commands. [RoboCup GPSR edge-case audit](results/robocup-rules-audit.md)

## Remaining experiments and what they need

Use fixed parsed triples for the planner and paired moving-robot experiments. Speaker trials measure the live speech-to-plan pipeline and are needed if the manuscript reports its accuracy, latency or spoken end-to-end performance. The ordering and recovery claims need physical calibration and paired trials with independently scored outcomes.

| Study | Prerequisites and output |
|---|---|
| Full Orin workload and navigation queries | A dedicated build of the tested GPSR revision is ready. Restore camera detection and the Jazzy GPSR vision overlay, and start localized navigation on the arena map. Repeat the timing with both speech and perception services active. Time map and path queries separately and record the deployed planner settings. |
| Optional speech-to-plan evaluation | Two speakers, the same ten independently labeled held-out triples, counterbalanced order, live microphone and confirmation, and synchronized audio/ROS logs. Freeze ASR, parser, prompts and map vocabulary. Use `plan_only=true` for the live trials. Replay the reference text through the parser and the reference actions through the planner to attribute the first error. |
| Robot calibration | A reserved arena and robot, the deployment map and working navigation, grasp detection, manipulation, vision and HRI. Verify the grasp topic and TF at the instruction point while parked. Then record actual trajectories, grasp occupancy and per-attempt skill times and outcomes. Fit speed, navigation overhead and skill durations on calibration runs and freeze them before evaluation. |
| Moving ordering | Six independently labeled parsed triples, two policies and two resets per policy for 24 runs. Use the same recovery policy, reset poses, objects and person scripts. Counterbalance order and log trajectory, reports, completion and return against the common deadline. |
| Moving recovery | Five conditions, three policies and two resets for 30 runs. Pair the initial plan, consumed time and scripted fault trigger by source command/action/attempt. Assign an observer or record synchronized video and ROS bags. Add failed release when occupancy can be observed independently. |
| Optional live spoken demonstration | Six fresh spoken triples after the system is frozen, with counterbalanced speakers and ordering. Independently score goals and arrival, capture what the operator heard, and retain an official score sheet for any awarded points. |

Use the official generator with the deployed arena vocabulary for live trials. Store generator revision and seed, sampled commands, rejected or unsupported families, independent goal labels, and any parser or rephrasing versions. Freeze batches before recording. The 16 simulation batches use apartment vocabulary.

Use a new JSONL `trial_log_file` per run. Record the physical trial boundary and pair-by-pair reset state. A synchronous backend call can run past the 420 s executor deadline, so capture actual subsystem stop times and the final TF pose. Use independent observations to score releases, delivery sites and spoken answers. Save one row per run and one event per attempt, linked to the input and software revisions. Record interventions and missing telemetry.

The historical runtime module accepts only coordinates and origin. Use those options for both planners in the direct timing comparison. Run the deployed cost settings on the port as a separate measurement. The current node records the configured Nav2-path flag. Measuring service readiness, unresolved legs, and lookup overhead needs a separate trace. The plan-ready log follows ROS confirmation and parsing, so use synchronized audio to locate end of speech.

The simulation results support the recovery table, paired ordering comparison, and failure-rate figure. The remaining physical and speech rows need their respective measurements. PDDL and LLM comparison rows require an implemented domain and a frozen model/prompt with a shared validator and execution policy. Cross-arena and high-fidelity transfer require the additional arena or ROS navigation replay. See the run protocol for commands and pilot details. [Experiments](experiments.md) · [Failure-rate figure](results/paper-failure-rates.pdf)

## Evidence and reproduction

The raw workstation evidence is in `out/experiments/2026-11-27-workstation/` in the local paper checkout. It contains the per-method summaries and planner latency samples, test logs, revision diffs, and a compressed archive of the attempt and trajectory traces. The `out/` directory is Git-ignored. The manifest, failure-rate figure and targeted planner traces are linked above.

From the paper checkout, use the Python environment from `sim/requirements-sim.txt` and the matching Home2 checkout at `../home2`. Choose unused output paths so the traces stay tied to this run.

```sh
python -m sim.recovery_trials --out out/reproduce/recovery
python -m sim.benchmark run scenarios/benchmark_2027.json --rates 0 0.1 0.2 0.4 --repeats 5 --out out/reproduce/checked-in
python -m sim.benchmark run results/held-out-manifest.json --rates 0 0.1 0.2 0.4 --repeats 5 --out out/reproduce/held-out
python -m sim.benchmark run scenarios/benchmark_2027.json --bonus-comparison --rates 0 0.2 --repeats 5 --out out/reproduce/bonus
```
