"""Parsed GPSR edge cases under the 2026.2 procedure and score sheet.

Known gaps are strict xfails so changes to the tested behavior are visible.
"""

from dataclasses import replace
from itertools import permutations
from random import Random
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from py_trees.common import Status as TreeStatus

from gpsr_merger.bt_builder import ExecutionHooks, RecoveryPolicy, build_tree
from gpsr_merger.merger import InterleavedPlan, NoInterleavingSchedule, merge
from gpsr_merger.recovery import GripperState
from gpsr_merger.status import Status
from sim.recovery_trials import _interleaved
from tests._merger_helpers import build_commands, describe_plan


def go(place):
    return {"action": "go_to", "location_to_go": place}


def order_cases(commands, coordinates, rooms=None):
    return merge(
        build_commands(commands),
        origin=coordinates["start"],
        origin_name="start",
        return_to="start",
        locator=coordinates.get,
        room_of=(rooms or {}).get,
    )


def index_of(plan, command, action):
    return next(i for i, step in enumerate(plan.actions)
                if (step.source_cmd, step.source_idx) == (command, action))


def tick_to_end(tree):
    for _ in range(200):
        tree.tick_once()
        if tree.status in (TreeStatus.SUCCESS, TreeStatus.FAILURE):
            return
    pytest.fail("The executor did not stop after 200 ticks")


def test_72_valid_triples_keep_location_gripper_and_issue_order():
    delivery = [go("shelf"), {"action": "pick_object", "object_to_pick": "cup"},
                go("counter"), {"action": "place_object"}]
    report = [go("kitchen"), {"action": "count", "target_to_count": "cups"},
              go("start"), {"action": "say_with_context", "previous_command_info": ["count"]}]
    escort = [go("couch"), {"action": "find_person_by_name", "name": "Angel"},
              {"action": "guide_person_to", "destination_room": "hall"}]
    rooms = {"counter": "kitchen", "couch": "living room"}
    rng = Random(20261127)
    for triple in permutations((delivery, report, escort)):
        for _ in range(12):
            sites = ("start", "shelf", "counter", "kitchen", "couch", "hall")
            coordinates = {name: (rng.uniform(-5, 5), rng.uniform(-5, 5)) for name in sites}
            plan = order_cases(triple, coordinates, rooms)
            expected = {}
            for cmd, actions in enumerate(triple):
                here = "start"
                for idx, raw in enumerate(actions):
                    if raw["action"] == "go_to":
                        here = raw["location_to_go"]
                    else:
                        expected[cmd, idx] = here
                        if raw["action"] == "guide_person_to":
                            here = raw["destination_room"]
            here, holder = "start", None
            seen = set()
            last = [-1, -1, -1]
            for step in plan.actions:
                cmd, idx = step.source_cmd, step.source_idx
                action = step.action
                if idx >= 0:
                    assert idx > last[cmd], describe_plan(plan)
                    last[cmd] = idx
                if action.action == "go_to":
                    here = action.location_to_go
                    continue
                assert (cmd, idx) not in seen
                seen.add((cmd, idx))
                assert here == expected[cmd, idx], describe_plan(plan)
                if action.action == "pick_object":
                    assert holder is None
                    holder = cmd
                if action.action == "place_object":
                    assert holder == cmd
                    holder = None
                if action.action == "guide_person_to":
                    here = action.destination_room
            assert seen == set(expected) and holder is None
            d, r = triple.index(delivery), triple.index(report)
            assert (index_of(plan, d, 3) < index_of(plan, r, 1)) == (d < r), describe_plan(plan)


@pytest.mark.parametrize("use_alias", [
    pytest.param(False, id="same-label"),
    pytest.param(True, id="aliased-label", marks=pytest.mark.xfail(
        strict=True, raises=AssertionError,
        reason="Two labels for the same resolved fixture can bypass dependencies")),
])
def test_fixture_dependencies_preserve_count_semantics(use_alias):
    destination = "counter"
    query = "kitchen counter" if use_alias else destination
    commands = [
        [go("shelf"), {"action": "pick_object", "object_to_pick": "cup"},
         go(destination), {"action": "place_object"}],
        [go(query), {"action": "count", "target_to_count": "cups"}],
        [go("office"), {"action": "answer_question"}],
    ]
    coordinates = {"start": (0, 0), "counter": (1, 0), "kitchen counter": (1, 0),
                   "shelf": (10, 0), "office": (8, 0)}
    plan = order_cases(commands, coordinates,
                       {"counter": "kitchen", "kitchen counter": "kitchen"})
    assert index_of(plan, 0, 3) < index_of(plan, 1, 1), describe_plan(plan)


def test_follow_until_cancelled_conservatively_orders_later_people_count():
    commands = [
        [go("couch"), {"action": "find_person_by_name", "name": "Angel"},
         {"action": "follow_person_until", "destination": "cancelled"}],
        [go("bathroom"), {"action": "count", "target_to_count": "people"}],
        [go("office"), {"action": "answer_question"}],
    ]
    coordinates = {"start": (0, 0), "bathroom": (1, 0), "couch": (10, 0), "office": (8, 0)}
    plan = order_cases(commands, coordinates)
    assert index_of(plan, 0, 2) < index_of(plan, 1, 1), describe_plan(plan)


def _truncated_pick_commands():
    return [
        [go("counter"), {"action": "pick_object", "object_to_pick": "mug"}],
        [go("shelf"), {"action": "pick_object", "object_to_pick": "book"}],
        [go("office"), {"action": "answer_question"}],
    ]


@pytest.mark.xfail(strict=True, raises=AssertionError, reason="Fallback emits the full malformed batch, including two unreleased picks")
def test_two_truncated_picks_do_not_produce_an_infeasible_plan():
    try:
        plan = merge(build_commands(_truncated_pick_commands()))
    except ValueError:
        return
    assert sum(step.action.action == "pick_object" for step in plan.actions) < 2, describe_plan(plan)


def test_executor_blocks_second_pick_and_preserves_unrelated_work():
    commands = build_commands(_truncated_pick_commands())
    fallback = [[replace(step, source_cmd=cmd) for step in merge([command]).actions]
                for cmd, command in enumerate(commands)]
    plan = InterleavedPlan(actions=[step for per_command in fallback for step in per_command],
                           fallback=fallback)
    state = SimpleNamespace(gripper=GripperState.EMPTY)

    def hold(action):
        state.gripper = GripperState.OCCUPIED
        return Status.EXECUTION_SUCCESS

    handler = SimpleNamespace(
        go_to=Mock(return_value=Status.EXECUTION_SUCCESS),
        pick_object=Mock(side_effect=hold),
        answer_question=Mock(return_value=Status.EXECUTION_SUCCESS),
    )
    tree = build_tree(plan, [handler], recovery_policy=RecoveryPolicy.SKIP_ONLY,
                      execution_hooks=ExecutionHooks(gripper_state=lambda: state.gripper))
    tick_to_end(tree)
    handler.pick_object.assert_called_once()
    assert handler.pick_object.call_args.args[0].object_to_pick == "mug"
    handler.answer_question.assert_called_once()
    assert "occupied" in tree.skipped[1, 1]


@pytest.mark.parametrize(("arrival", "on_time"), [(419.9, True), (420.0, True), (420.001, False)])
def test_final_return_uses_actual_arrival_through_seven_minute_boundary(arrival, on_time):
    plan = merge(build_commands([[{"action": "answer_question"}]] * 3))
    clock = SimpleNamespace(now=0.0)

    def return_home(deadline):
        assert deadline == 420.0
        clock.now = arrival
        return True

    handler = SimpleNamespace(answer_question=Mock(return_value=Status.EXECUTION_SUCCESS))
    tree = build_tree(plan, [handler], execution_hooks=ExecutionHooks(
        clock=lambda: clock.now, deadline=420.0, return_to_start=return_home
    ))
    tick_to_end(tree)
    assert handler.answer_question.call_count == 3
    assert tree.returned is on_time


def test_three_indivisible_tasks_cannot_satisfy_forced_interleaving():
    commands = build_commands([[go(place), {"action": "answer_question"}]
                               for place in ("office", "kitchen", "hall")])
    for allowed in (None, False):
        assert len([step for step in merge(commands, interleaved=allowed).actions
                    if step.action.action == "answer_question"]) == 3
    with pytest.raises(NoInterleavingSchedule):
        merge(commands, interleaved=True)


@pytest.mark.parametrize(("middle_status", "middle_purpose", "observed"), [
    ("EXECUTION_SUCCESS", "plan", True),
    ("EXECUTION_ERROR", "plan", False),
    ("EXECUTION_SUCCESS", "reacquire", False),
])
def test_nominal_bonus_trace_requires_successful_work_between_command_parts(
        middle_status, middle_purpose, observed):
    events = [
        {"cmd": cmd, "phase": "end", "kind": "count", "status": status, "purpose": purpose}
        for cmd, status, purpose in [
            (0, "EXECUTION_SUCCESS", "plan"), (1, middle_status, middle_purpose),
            (0, "EXECUTION_SUCCESS", "plan"), (2, "EXECUTION_SUCCESS", "plan"),
        ]
    ]
    assert _interleaved({"events": events}) is observed
