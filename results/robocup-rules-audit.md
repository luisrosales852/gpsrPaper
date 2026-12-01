# RoboCup GPSR edge-case audit

## 2026-11-28 audit against the 2027 draft

**The nominal planner passes. The current Home2 implementation has competition-readiness gaps.** RoboCup@Home labels the 2027 rules a draft. GPSR calls for three spoken commands, a demonstrated plan, a return to the instruction point and a seven-minute limit. The 200-point bonus requires successful, meaningful interleaving after receiving all three commands together. Partial scoring and speech-recognition bypass are referee scoring items. [Rulebook status](https://github.com/RoboCupAtHome/RuleBook/blob/master/README.md) · [GPSR procedure](https://github.com/RoboCupAtHome/RuleBook/blob/master/tasks/GPSR.tex) · [GPSR score sheet](https://raw.githubusercontent.com/RoboCupAtHome/RuleBook/master/scoresheets/GPSR.tex)

The current working trees were tested on the workstation, based on gpsrPaper `626dd264` and Home2 `c5728e606`. The Home2 task-manager and merger file hashes were `5c181608` and `3a8ce282`. Each planner passed **64/64 scenarios and 96 tests**, with the same **three expected failures**. Running the edge-case suite with expected-failure marks disabled reproduced all three. The additional Home2 checks ran source methods with ROS, BAML and skill dependencies represented by test doubles. The installed adapter suite could not collect on this workstation because `rclpy` was unavailable. The Orin results below are from the prior audit.

| Area | Finding on the current checkout |
|---|---|
| Three valid commands before execution | The first empty or failed parse prompts a retry. After another invalid parse, the node can fill the third slot with an empty command and enter planning. A `batch_size=2` override also starts planning early. The normal default is three. [Intake and batch transition](../../home2/task_manager/scripts/gpsr_task_manager.py#L865) |
| Instruction point and intake mode | A failed door check still invokes navigation. A failed approach still advances to command intake. The startup prompt says “one by one” in batch mode, where Home2 collects the commands before executing them. [Startup state](../../home2/task_manager/scripts/gpsr_task_manager.py#L769) |
| Plan demonstration | A successful LLM rewrite can change a destination in the final spoken plan. The check accepted “garage” for an actual plan that said “kitchen.” [Plan rendering](../../home2/task_manager/scripts/gpsr_task_manager.py#L552) |
| Correct execution after reordering | In both planners, two names for the same fixture can permit a count before the preceding placement. An open-ended follow can cross a later people count. A malformed pair of unreleased picks still produces a plan with both picks. The executor blocks the second pick when the gripper is occupied. [Reproduction fixtures](../tests/test_rulebook_edge_cases.py#L102) |
| Following people | The deployed code defaults to guiding in place of following. A successful guide returns `EXECUTION_SUCCESS` for the follow action. A referee needs the actual requested follow outcome for completion credit. [Follow handler](../../home2/task_manager/task_manager/subtask_managers/gpsr_tasks.py#L182) |
| Seven-minute limit and return | The default batch executor checks the deadline and verifies final pose. Live intake can still enter planning after expiry. The one-by-one branch starts with no local task deadline. Home2 also marks a verified return at exactly 420.0 s late, while the paper executor counts the boundary as on time. The local clock does not take referee pause signals, and outstanding navigation calls can continue past the remaining budget. [Live clock and intake](../../home2/task_manager/scripts/gpsr_task_manager.py#L769) · [Final return](../../home2/task_manager/scripts/gpsr_task_manager.py#L436) · [Navigation backend call](../../home2/task_manager/task_manager/subtask_managers/nav_tasks.py#L354) |

The documented lab batch counts the dishes before picking up the cup in both plans. With lab-map coordinates and straight-line distances, issued order visits the dinner table twice and totals 19.4 m. Merging visits it once and totals 9.6 m, with the coffee-table count between pick and handoff. The distances are planning estimates from coordinates. The JSON replay is an ordering experiment that bypasses speech recognition. [Lab batch](../experiments.md#3-test-with-real-robot)

A fresh fault-free simulation ran 64 method–batch–layout combinations. The ordinary merger and issued order each completed all three goals and returned in all 16 of their runs. The merger met the simulation's bonus-evidence check in 8 of 16, compared with 0 of 16 for issued order. The scorer checks successful interleaved work and a measured saving against a completed baseline. A live competition result requires referee-observed spoken intake, plan demonstration, actual goals, return and meaningful interleaving. [Simulation bonus check](../sim/benchmark.py#L281) · [GPSR procedure](https://github.com/RoboCupAtHome/RuleBook/blob/master/tasks/GPSR.tex)

The workstation checks and outputs are in `out/experiments/2026-11-28-robocup-rule-audit/`. Run the Home2 source checks from the paper checkout with `PYTHONPATH=../home2/task_manager .venv/bin/python out/experiments/2026-11-28-robocup-rule-audit/check_home2.py`.

## 2026-11-27 audit

The tested revision handles the nominal fixtures and several difficult ordering and deadline cases. Seven counterexamples reproduced across planner and adapter tests. The findings identify cases that can change a command outcome or undermine evidence for a plan demonstration or interleaving bonus.

## Rules used

The published 2026.2 GPSR procedure calls for three commands, an instruction-point return, and meaningful successful interleaving for the bonus when the robot receives all three commands as a batch. The score sheet gives seven minutes and assesses spoken-command understanding, plan demonstration, and task completion separately. The GPSR procedure and score sheet in the 2027 draft matched those provisions when checked on 2026-11-27. [2026.2 GPSR procedure](https://github.com/RoboCupAtHome/RuleBook/blob/2026.2/tasks/GPSR.tex) · [2026.2 score sheet](https://github.com/RoboCupAtHome/RuleBook/blob/2026.2/scoresheets/GPSR.tex) · [2027 draft GPSR procedure](https://github.com/RoboCupAtHome/RuleBook/blob/master/tasks/GPSR.tex) · [2027 draft score sheet](https://github.com/RoboCupAtHome/RuleBook/blob/master/scoresheets/GPSR.tex)

## Test results

| Target | Result |
|---|---|
| gpsrPaper `626dd264` | 64/64 declarative scenarios. Full suite 96 passed and 3 expected failures. |
| Home2 port `c5728e606` | 64/64 declarative scenarios with the robot modules. Full suite 96 passed and the same 3 expected failures. |
| Installed Home2 adapter on the Orin `c5728e606` | 10 passed and 4 expected failures, with mocked subsystems and no hardware devices in the test container. Nine of the passing cases are the existing adapter suite. |

The new planner checks include 72 valid triples formed by permuting a delivery, an information report, and an escort over seeded coordinate layouts. An independent walk over the emitted actions checks source indices, skill locations, gripper ownership, and the relative order of a delivery and a count affected by it. All 72 passed on both implementations.

Other passing cases verify that the executor blocks a second pick while it holds the first object and continues unrelated work. A modeled final return at 419.9 s or exactly 420.0 s counted on time, and 420.001 s was late. Forcing interleaving of three indivisible commands raised `NoInterleavingSchedule`. The simulator's work-trace classifier counted a successful intervening action and ignored failed attempts and internal reacquisition. These are planner and executor observations. Meaningful time or motion savings, the actual spoken plan, and the competition decision still depend on a referee-observed run.

## Reproduced gaps

| Case | Observed behavior | Outcome to protect |
|---|---|---|
| Two labels for the same fixture | The plan counted cups at `kitchen counter` before the earlier command placed the cup on `counter`. The same-label control preserved the dependency. | Use the resolved fixture identity when checking conflicts. |
| Follow until told to stop | The plan counted people in the bathroom before the earlier follow. The parser sentinel `cancelled` became a specific map key in the dependency model, even though the final location is unknown. | Treat the exit and possible change in person location as unknown. |
| Two truncated pick commands | The infeasible batch produced a fallback with two picks and no release. With an occupied-gripper reading, the executor blocked the second pick and ran the independent third task. | Reject the infeasible parsed plan before presenting it to the operator. |
| Empty third parse | A successful parser status with zero actions filled the third live intake slot and selected the execution state. | Count a command after checking it has executable actions. |
| Failed third parse | An explicit parser error with zero actions reached the same execution state. | Keep the slot open and request another attempt or handle the failure explicitly. |
| Incorrect plan announcement | A mocked successful rewrite changed the destination from kitchen to garage, and the announcement used the changed text. | Demonstrate the actual plan with faithful rendered action labels. |
| Follow replaced by guiding | The configured follow handler returned success after guiding the person to the named destination. | Score the actual follow outcome and distinguish an offered alternative. |

The alias, open-ended follow, and truncated pick cases affect planning. The remaining cases affect live intake, the announcement, or execution status. Shorter or invalid batches and an incorrect announcement can undermine eligibility evidence even when a valid-looking interleaving is emitted. Physical trials still need independently observed goals, the instruction-point return, the referee's clock including pauses, and meaningful time or motion savings.

## Reproduction

From the paper checkout, use the simulation Python environment. The second invocation shows the actual failed assertions for the known gaps.

```sh
python -m pytest -q -rx tests/test_rulebook_edge_cases.py
python -m pytest -q --runxfail tests/test_rulebook_edge_cases.py
```

In a sourced Home2 ROS 2 environment with BAML and FRIDA interfaces built, use the adapter suites below. They mock the robot subsystems.

```sh
python -m pytest -q -rx task_manager/test/test_gpsr_batch_adapter.py task_manager/test/test_gpsr_rulebook_adapter.py
```

Strict expected-failure markers preserve the counterexamples and turn a future unexpected pass into a visible test result. The raw suite and counterexample logs are in the local paper checkout at `out/experiments/2026-11-27-robocup-rule-audit/`.
