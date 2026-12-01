"""Scene-graph dependencies: aliases, deep containment and object kinds.

    python3 -m tests.test_scene_graph      # or: pytest tests/test_scene_graph.py

The randomized test treats the scene graph as ground truth for which actions
interfere, and compares two planners on the same batches:

* place-only  - ``merge(room_of=...)``, the paper's current model;
* scene graph - ``merge(scene=...)``.

It reports how often each one breaks ground-truth conflict order (a possibly
wrong answer) and how many cross-command orderings each imposes (lost freedom).
"""

import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from gpsr_merger.merger import (  # noqa: E402
    _annotate_effects,
    _build_holding_after,
    _build_needs,
    _decompose,
    _euclidean_distance,
    _optimal_schedule,
    _place_overlap,
    _cost_matrix,
    merge,
)
from gpsr_merger.scene_graph import SceneGraph  # noqa: E402
from tests._heldkarp_oracle import heldkarp_schedule  # noqa: E402
from tests._merger_helpers import (  # noqa: E402
    build_commands,
    conflict_order_preserved,
    gripper_invariant_holds,
    make_locator,
    make_room_of,
    non_goto_actions_preserved,
    per_command_order_preserved,
)

SEED = 20261201
N_RANDOM = 400
ORACLE_MAX_M = 11

SCENE = SceneGraph(
    parent={
        "kitchen": "house", "living room": "house", "hall": "house",
        "kitchen table": "kitchen", "counter": "kitchen", "counter shelf": "counter",
        "trash bin": "kitchen",
        "couch": "living room", "side table": "living room", "bookshelf": "living room",
        "top shelf": "bookshelf", "start": "hall",
    },
    aliases={"dining table": "kitchen table", "side tables": "side table",
             "sofa": "couch", "waste basket": "trash bin", "kitchen counter": "counter"},
    categories={"drinkware": ["cup", "mug"], "dishware": ["plate", "bowl"],
                "fruit": ["apple", "orange"], "snacks": ["chips", "cookies"]},
)
# What the place-only planner knows: one-level rooms, exact names only.
ROOMS = {
    "kitchen table": "kitchen", "counter": "kitchen", "counter shelf": "kitchen",
    "trash bin": "kitchen", "couch": "living room", "side table": "living room",
    "bookshelf": "living room", "top shelf": "living room",
}
COORDS = {
    "kitchen table": [0, 0], "dining table": [0, 0], "counter": [1.5, 1],
    "kitchen counter": [1.5, 1], "counter shelf": [1.6, 1.1], "trash bin": [-1, 2],
    "waste basket": [-1, 2], "kitchen": [0.5, 1], "couch": [8, 0], "sofa": [8, 0],
    "side table": [9, 2], "side tables": [9, 2], "bookshelf": [7, 3], "top shelf": [7.1, 3.1],
    "living room": [8, 1.5], "start": [4, -3],
}
OBJ_PLACES = ["kitchen table", "dining table", "counter", "kitchen counter", "counter shelf",
              "side table", "side tables", "bookshelf", "top shelf", "kitchen"]
OBJECTS = ["cup", "mug", "plate", "bowl", "apple", "orange", "chips"]
COUNT_TARGETS = ["cups", "plates", "apples", "fruit", "drinkware", "snacks", "people", "objects"]


def _g(place):
    return {"action": "go_to", "location_to_go": place}


def _random_command(rng):
    kind = rng.choice(["fetch", "fetch", "count", "count", "describe", "guide"])
    if kind == "fetch":
        dst = rng.choice(["start", "couch", "sofa", "side table", "trash bin", "waste basket"])
        return [_g(rng.choice(OBJ_PLACES)), {"action": "pick_object", "object_to_pick": rng.choice(OBJECTS)},
                _g(dst), {"action": rng.choice(["give_object", "place_object"])}]
    if kind == "count":
        return [_g(rng.choice(OBJ_PLACES + ["living room"])),
                {"action": "count", "target_to_count": rng.choice(COUNT_TARGETS)},
                _g("start"), {"action": "say_with_context", "user_instruction": "count"}]
    if kind == "describe":
        return [_g(rng.choice(OBJ_PLACES)),
                {"action": "get_visual_info", "measure": "biggest",
                 "object_category": rng.choice(["fruit", "dishware", "object", "snacks"])},
                _g("start"), {"action": "say_with_context", "user_instruction": "biggest"}]
    return [_g(rng.choice(["couch", "sofa", "bookshelf"])), {"action": "find_person_by_name", "name": "Jane"},
            {"action": "guide_person_to", "destination_room": rng.choice(["kitchen", "living room"])}]


def _random_batch(rng):
    while True:
        cmds = [_random_command(rng) for _ in range(3)]
        if sum(1 for c in cmds for a in c if a["action"] == "go_to") <= ORACLE_MAX_M:
            return cmds


def _needs(commands, room_of=None, scene=None):
    per_cmd = [_decompose(c, cmd) for c, cmd in enumerate(commands)]
    for segs, cmd in zip(per_cmd, commands):
        _annotate_effects(segs, cmd, scene)
    flat = [s for segs in per_cmd for s in segs]
    seg_ids, gi = [], 0
    for segs in per_cmd:
        seg_ids.append(list(range(gi, gi + len(segs))))
        gi += len(segs)
    needs = _build_needs(per_cmd, _place_overlap(flat, room_of, scene))
    return flat, seg_ids, _build_holding_after(per_cmd), needs


def _n_constraints(needs):
    return sum(len(req) for per_cmd in needs for req in per_cmd)


def _plan_travel(plan, locator, origin):
    last, total = origin, 0.0
    for pa in plan.actions:
        if pa.action.action == "go_to":
            xy = locator(pa.action.location_to_go)
            if xy is not None:
                total += ((xy[0] - last[0]) ** 2 + (xy[1] - last[1]) ** 2) ** 0.5
                last = xy
    return total


# ---- unit checks on the graph itself ------------------------------------------

def test_aliases_plurals_and_articles_resolve():
    assert SCENE.place("Dining_Table") == "kitchen table"
    assert SCENE.place("the side tables") == "side table"
    assert SCENE.place("SOFA") == "couch"
    assert SCENE.place("pantry") is None


def test_containment_has_any_depth():
    assert SCENE.contains("kitchen", "counter shelf")
    assert SCENE.contains("house", "top shelf")
    assert not SCENE.contains("counter", "kitchen table")
    assert SCENE.ancestors("counter shelf") == ["counter shelf", "counter", "kitchen", "house"]


def test_object_extensions_are_conservative():
    assert SCENE.object_extension("apples") == frozenset({"apple"})
    assert SCENE.object_extension("fruit") == frozenset({"apple", "orange"})
    assert SCENE.object_extension("object") is None  # any object
    assert SCENE.object_extension("spaceship") is None  # unknown: any object
    assert SCENE.target_domain("people wearing red") == "people"
    assert SCENE.target_domain("cups") == "objects"
    assert SCENE.target_domain("spaceships") is None


def test_cycles_are_rejected():
    try:
        SceneGraph(parent={"a": "b", "b": "a"})
    except ValueError:
        return
    raise AssertionError("cycle accepted")


def test_apartment_scene_graph():
    from sim.world import World  # stdlib only; no MuJoCo needed

    g = World().scene_graph()
    assert g.place("side_tables") == g.place("side table") == "side table"
    assert g.place("start_location") == "start"
    assert g.ancestors("counter") == ["counter", "kitchen", "house"]
    assert g.object_extension("fruit") == frozenset({"apple", "orange", "melon"})


# ---- randomized comparison ---------------------------------------------------

def test_random_batches_scene_vs_place_only():
    rng = random.Random(SEED)
    locator = make_locator(COORDS)
    room_of = make_room_of(ROOMS)
    stats = dict(place_broken=0, scene_broken=0, place_cons=0, scene_cons=0,
                 fewer=0, more=0, travel_place=0.0, travel_scene=0.0, n=0)
    for _ in range(N_RANDOM):
        cmds_json = _random_batch(rng)
        commands = build_commands(cmds_json)
        origin = (rng.uniform(0, 9), rng.uniform(-3, 3))

        flat, seg_ids, holding_after, needs_s = _needs(commands, scene=SCENE)
        _, _, _, needs_p = _needs(commands, room_of=room_of)
        distance = _euclidean_distance(locator, origin)
        dp = _optimal_schedule(flat, seg_ids, holding_after, distance, True, needs_s)
        hk = heldkarp_schedule(flat, holding_after, distance, True, needs_s)
        if hk is not None:
            seed, edge = _cost_matrix(flat, distance, True)
            cost = lambda s: seed[s[0]] + sum(edge[a][b] for a, b in zip(s, s[1:]))  # noqa: E731
            assert abs(cost(dp) - cost(hk)) < 1e-3, cmds_json

        p_scene = merge(commands, locator=locator, origin=origin, scene=SCENE)
        p_place = merge(commands, locator=locator, origin=origin, room_of=room_of)
        if not gripper_invariant_holds(p_scene.actions):
            continue
        stats["n"] += 1
        assert per_command_order_preserved(p_scene.actions, len(commands))
        assert non_goto_actions_preserved(p_scene, commands)
        # Soundness: the scene planner never breaks ground-truth conflict order.
        assert conflict_order_preserved(p_scene.actions, commands, scene=SCENE), cmds_json
        stats["place_broken"] += not conflict_order_preserved(p_place.actions, commands, scene=SCENE)
        cs, cp = _n_constraints(needs_s), _n_constraints(needs_p)
        stats["scene_cons"] += cs
        stats["place_cons"] += cp
        stats["fewer"] += cs < cp
        stats["more"] += cs > cp
        stats["travel_scene"] += _plan_travel(p_scene, locator, origin)
        stats["travel_place"] += _plan_travel(p_place, locator, origin)

    n = stats["n"]
    print(
        f"scene graph vs place-only on {n} random 3-command batches:\n"
        f"  ground-truth conflict order broken: place-only {stats['place_broken']}, "
        f"scene {stats['scene_broken']}\n"
        f"  cross-command constraints: place-only {stats['place_cons']}, scene {stats['scene_cons']} "
        f"(scene fewer in {stats['fewer']} batches, more in {stats['more']})\n"
        f"  mean planned travel: place-only {stats['travel_place'] / n:.2f} m, "
        f"scene {stats['travel_scene'] / n:.2f} m"
    )
    assert stats["place_broken"] > 0
    assert stats["fewer"] > 0
    return stats


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print(f"PASS  {name}")
