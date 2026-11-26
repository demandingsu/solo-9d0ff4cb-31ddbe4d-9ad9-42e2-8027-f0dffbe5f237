"""指路口令规划器与 /api/guide 接口测试。"""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from app.guide import (
    ERROR_AMBIGUOUS,
    ERROR_DISCONNECTED,
    TURN_LEFT,
    TURN_RIGHT,
    TURN_STRAIGHT,
    TURN_UTURN,
    classify_turn,
    inward_heading,
    plan_guide,
)
from app.main import app

client = TestClient(app)
EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


# --------------------------------------------------------------------------- #
# 构造工具
# --------------------------------------------------------------------------- #


def gnode(r, c, nid, x, y, connector=False):
    return {
        "cell_row": r,
        "cell_col": c,
        "local_id": nid,
        "global_position": {"x": x, "y": y},
        "is_connector": connector,
    }


def glink(a, b):
    return {"a_local_id": a, "b_local_id": b}


def body_with(nodes, links, entrance=(0.5, 0.0), target=("0", "0", "p"), rows=1, cols=1):
    r, c, nid = target
    return {
        "feasible": True,
        "rows": rows,
        "cols": cols,
        "entrance": {"x": entrance[0], "y": entrance[1]},
        "plan": [
            {
                "row": 0,
                "col": 0,
                "panel_id": "T",
                "nodes": nodes,
                "links": links,
            }
        ],
        "target": {"row": int(r), "col": int(c), "node_id": nid},
    }


def one_cell(nodes_xy, links, target_id, entrance=(0.5, 0.0)):
    """nodes_xy: [(id,x,y,connector?)]，全部放在 (0,0) 格。"""
    nodes = [
        gnode(0, 0, nid, x, y, conn)
        for (nid, x, y, *rest) in nodes_xy
        for conn in [rest[0] if rest else False]
    ]
    body = body_with(
        nodes, links, entrance=entrance, target=("0", "0", target_id)
    )
    return body


# --------------------------------------------------------------------------- #
# 角度归类
# --------------------------------------------------------------------------- #


class TestAngles:
    def test_cardinal_directions_y_down(self):
        # 前进方向朝下（上缘入口）：图面右侧 = 行路人的左转。
        assert classify_turn(0, 1, 1, 0)[0] == TURN_LEFT
        assert classify_turn(0, 1, -1, 0)[0] == TURN_RIGHT
        assert classify_turn(0, 1, 0, 1)[0] == TURN_STRAIGHT
        assert classify_turn(0, 1, 0, -1)[0] == TURN_UTURN

    def test_heading_east(self):
        assert classify_turn(1, 0, 0, -1)[0] == TURN_LEFT  # 东 -> 北（图面上方）
        assert classify_turn(1, 0, 0, 1)[0] == TURN_RIGHT
        assert classify_turn(1, 0, 1, 0)[0] == TURN_STRAIGHT
        assert classify_turn(1, 0, -1, 0)[0] == TURN_UTURN

    def test_straight_threshold_inclusive_30(self):
        import math

        # 与前进方向（朝下）夹角恰好 30°：(sin30, cos30)。
        ex, ey = 0.5, math.cos(math.radians(30))
        cat, _, delta = classify_turn(0, 1, ex, ey)
        assert delta == pytest.approx(30.0, abs=1e-9)
        assert cat == TURN_STRAIGHT
        # 31° 必须不再算直行。
        v = (math.sin(math.radians(31)), math.cos(math.radians(31)))
        assert classify_turn(0, 1, v[0], v[1])[0] == TURN_LEFT

    def test_near_180_is_uturn_only_close_to_exact(self):
        assert classify_turn(1, 0, -1, 1e-12)[0] == TURN_UTURN
        # 150° 仍是普通转弯（按符号分左右），不是掉头。
        v = (-0.8660254, 0.5)
        cat, _, delta = classify_turn(1, 0, v[0], v[1])
        assert delta == pytest.approx(150.0, abs=1e-4)
        assert cat == TURN_RIGHT


class TestInwardHeading:
    def test_four_edges(self):
        assert inward_heading(0.5, 0, 2, 2) == (0.0, 1.0)
        assert inward_heading(0.5, 2, 2, 2) == (0.0, -1.0)
        assert inward_heading(0, 0.5, 2, 2) == (1.0, 0.0)
        assert inward_heading(2, 0.5, 2, 2) == (-1.0, 0.0)


# --------------------------------------------------------------------------- #
# 基本走法
# --------------------------------------------------------------------------- #


class TestCorridor:
    def test_single_exit_means_no_command(self):
        body = one_cell(
            [
                ("t", 0.5, 0.0, True),
                ("a", 0.5, 0.5),
                ("p", 0.8, 0.8),
            ],
            [glink("t", "a"), glink("a", "p")],
            "p",
        )
        g = plan_guide(body)
        assert g["found"] is True
        assert g["command_count"] == 0
        # 0.5 + sqrt(0.3^2+0.3^2)
        assert g["total_length"] == pytest.approx(0.9242640687, abs=1e-6)
        assert len(g["segments"]) == 2

    def test_target_equals_entrance(self):
        body = one_cell([("t", 0.5, 0.0, True)], [], "t")
        g = plan_guide(body)
        assert g["found"] is True
        assert g["command_count"] == 0
        assert g["total_length"] == 0


class TestForkCommands:
    def _plus(self, target):
        return one_cell(
            [
                ("t", 0.5, 0.0, True),
                ("j", 0.5, 0.5),
                ("l", 0.0, 0.5),
                ("r", 1.0, 0.5),
                ("s", 0.5, 1.0),
            ],
            [glink("t", "j"), glink("j", "l"), glink("j", "r"), glink("j", "s")],
            target,
        )

    def test_from_north_east_arm_is_left(self):
        g = plan_guide(self._plus("r"))
        assert g["found"] is True
        assert g["command_count"] == 1
        cmd = g["commands"][0]
        assert cmd["type"] == TURN_LEFT
        assert cmd["text"] == "左转"
        assert (cmd["location"]["x"], cmd["location"]["y"]) == (0.5, 0.5)
        assert cmd["exit_count"] == 3
        assert cmd["unique"] is True

    def test_from_north_west_arm_is_right(self):
        g = plan_guide(self._plus("l"))
        assert g["commands"][0]["type"] == TURN_RIGHT

    def test_from_north_south_arm_is_straight(self):
        g = plan_guide(self._plus("s"))
        assert g["commands"][0]["type"] == TURN_STRAIGHT

    def test_same_fork_from_west_east_arm_is_straight(self):
        # 同一个十字岔口，入口改到左缘西端接头，朝东进入；东侧出口变直行。
        body = self._plus("r")
        body["entrance"] = {"x": 0.0, "y": 0.5}
        g = plan_guide(body)
        assert g["found"] is True
        assert g["commands"][0]["type"] == TURN_STRAIGHT
        assert g["commands"][0]["incoming_heading"] == {"x": 1.0, "y": 0.0}


# --------------------------------------------------------------------------- #
# 唯一性 / 歧义 / 不通
# --------------------------------------------------------------------------- #


class TestAmbiguity:
    def test_two_right_buckets_are_ambiguous(self):
        body = one_cell(
            [
                ("t", 0.5, 0.0, True),
                ("j", 0.5, 0.45),
                ("a", 0.15, 0.60),
                ("b", 0.10, 0.80),
            ],
            [glink("t", "j"), glink("j", "a"), glink("j", "b")],
            "b",
        )
        g = plan_guide(body)
        assert g["found"] is False
        assert g["error_type"] == ERROR_AMBIGUOUS
        assert g["ambiguous"] is True
        assert g["graph_reachable"] is True
        assert "口令有歧义" in g["reason"]
        amb = g["ambiguity"]
        assert amb["type"] == TURN_RIGHT
        assert len(amb["colliding_exits"]) == 2

    def test_disconnected_target(self):
        body = one_cell(
            [
                ("t", 0.5, 0.0, True),
                ("p", 0.5, 0.5),
                ("q", 0.2, 0.2),
            ],
            [glink("t", "p")],
            "q",
        )
        g = plan_guide(body)
        assert g["found"] is False
        assert g["error_type"] == ERROR_DISCONNECTED
        assert g["disconnected"] is True
        assert "凸线不通" in g["reason"]

    def test_reroutes_via_loop_to_avoid_approach_ambiguity(self):
        # 从 e 直下 F 时 x1/x2 都是“左转”，口令歧义；
        # 绕环 e-L-W-F 从西侧进入 F 后，x1 变直行、唯一，可抵达 T。
        nodes = [
            ("e", 0.5, 0.0, True), ("F", 0.5, 0.5),
            ("x1", 0.9, 0.7), ("T", 1.15, 0.9), ("x2", 0.85, 0.95),
            ("W", 0.1, 0.5), ("L", 0.15, 0.15),
        ]
        links = [
            glink("e", "F"), glink("F", "x1"), glink("x1", "T"),
            glink("F", "x2"), glink("F", "W"), glink("W", "L"), glink("L", "e"),
        ]
        g = plan_guide(one_cell(nodes, links, "T"))
        assert g["found"] is True
        assert g["command_count"] == 2
        assert [c["type"] for c in g["commands"]] == [TURN_RIGHT, TURN_STRAIGHT]
        assert [w["node_id"] for w in g["route"]] == ["e", "L", "W", "F", "x1", "T"]

    def test_unknown_target_ref(self):
        body = one_cell(
            [("t", 0.5, 0.0, True), ("p", 0.5, 0.5)],
            [glink("t", "p")],
            "p",
        )
        body["target"]["node_id"] = "nope"
        g = plan_guide(body)
        assert g["found"] is False
        assert g["error_type"] == "target_not_found"

    def test_missing_plan_is_invalid(self):
        g = plan_guide({"target": {"row": 0, "col": 0, "node_id": "x"}})
        assert g["found"] is False
        assert g["error_type"] == "invalid_request"


# --------------------------------------------------------------------------- #
# 接缝拼合
# --------------------------------------------------------------------------- #


def two_cell_body(left_nodes, left_links, right_nodes, right_links, target):
    return {
        "feasible": True,
        "rows": 1,
        "cols": 2,
        "entrance": {"x": 0.5, "y": 0.0},
        "plan": [
            {"row": 0, "col": 0, "panel_id": "L",
             "nodes": left_nodes, "links": left_links},
            {"row": 0, "col": 1, "panel_id": "R",
             "nodes": right_nodes, "links": right_links},
        ],
        "target": target,
    }


class TestSeams:
    def test_only_opposing_inner_seam_connectors_join(self):
        body = two_cell_body(
            [
                gnode(0, 0, "t", 0.5, 0.0, True),
                gnode(0, 0, "a", 0.5, 0.5),
                gnode(0, 0, "R", 1.0, 0.5, True),
            ],
            [glink("t", "a"), glink("a", "R")],
            [
                gnode(0, 1, "L", 1.0, 0.5, True),
                gnode(0, 1, "p", 1.5, 0.5),
            ],
            [glink("L", "p")],
            {"row": 0, "col": 1, "node_id": "p"},
        )
        g = plan_guide(body)
        assert g["found"] is True
        assert g["diagnostics"]["inner_seam_count"] == 1
        assert g["command_count"] == 0
        seam_wp = [w for w in g["route"] if w["is_seam"]]
        assert seam_wp and len(seam_wp[0]["node_refs"]) == 2

    def test_seam_pools_exits_from_both_sides(self):
        # 到达接缝簇后，右侧板上一上一下两个出口一起参与口令唯一性判断。
        body = two_cell_body(
            [
                gnode(0, 0, "t", 0.5, 0.0, True),
                gnode(0, 0, "a", 0.5, 0.5),
                gnode(0, 0, "R", 1.0, 0.5, True),
            ],
            [glink("t", "a"), glink("a", "R")],
            [
                gnode(0, 1, "L", 1.0, 0.5, True),
                gnode(0, 1, "up", 1.5, 0.15),
                gnode(0, 1, "down", 1.5, 0.85),
            ],
            [glink("L", "up"), glink("L", "down")],
            {"row": 0, "col": 1, "node_id": "down"},
        )
        g = plan_guide(body)
        assert g["found"] is True
        cmd = g["commands"][0]
        assert cmd["type"] == TURN_RIGHT  # 朝东，向南/图面下方 = 右转
        assert {ref["col"] for ref in cmd["node_refs"]} == {0, 1}
        assert cmd["exit_count"] == 2

    def test_colocated_non_connector_nodes_stay_separate(self):
        # 接缝同址但都不是接头：不得拼合 -> 凸线不通。
        body = two_cell_body(
            [
                gnode(0, 0, "t", 0.5, 0.0, True),
                gnode(0, 0, "a", 0.5, 0.5),
                gnode(0, 0, "X", 1.0, 0.5, False),
            ],
            [glink("t", "a"), glink("a", "X")],
            [
                gnode(0, 1, "Y", 1.0, 0.5, False),
                gnode(0, 1, "p", 1.5, 0.5),
            ],
            [glink("Y", "p")],
            {"row": 0, "col": 1, "node_id": "p"},
        )
        g = plan_guide(body)
        assert g["found"] is False
        assert g["error_type"] == ERROR_DISCONNECTED
        assert g["diagnostics"]["inner_seam_count"] == 0

    def test_zero_length_link_coalesces(self):
        body = one_cell(
            [
                ("t", 0.5, 0.0, True),
                ("j", 0.5, 0.5),
                ("j2", 0.5, 0.5),
                ("p", 0.7, 0.7),
            ],
            [glink("t", "j"), glink("j", "j2"), glink("j2", "p")],
            "p",
        )
        g = plan_guide(body)
        assert g["found"] is True
        assert g["total_length"] == pytest.approx(0.7828427, abs=1e-6)


# --------------------------------------------------------------------------- #
# 优化目标：口令最少 -> 凸线最短
# --------------------------------------------------------------------------- #


class TestOptimization:
    def test_fewer_commands_beats_shorter_length(self):
        # A 线：1 条口令但绕远；B 线更短却多一个岔口（2 条口令）。
        nodes = [
            ("e", 0.5, 0.0, True),
            ("f", 0.5, 0.4),
            ("a1", 0.5, 0.95),
            ("b1", 0.9, 0.4),
            ("d", 1.0, 0.15),
            ("tt", 0.9, 0.8),
        ]
        links = [
            glink("e", "f"),
            glink("f", "a1"), glink("a1", "tt"),   # A：无额外岔口
            glink("f", "b1"), glink("b1", "tt"),   # B：b1 是岔口
            glink("b1", "d"),
        ]
        body = one_cell(nodes, links, "tt")
        g = plan_guide(body)
        assert g["found"] is True
        assert g["command_count"] == 1
        visited = {w["node_id"] for w in g["route"]}
        assert "a1" in visited
        assert "b1" not in visited

    def test_same_command_count_shorter_length_wins(self):
        # 菱形两条绕行，都只在 f 处发 1 条口令，近的 B 胜出。
        nodes = [
            ("e", 0.5, 0.0, True),
            ("f", 0.5, 0.4),
            ("a", 0.05, 0.95),
            ("b", 0.8, 0.7),
            ("tt", 0.5, 1.0),
        ]
        links = [
            glink("e", "f"),
            glink("f", "a"), glink("a", "tt"),
            glink("f", "b"), glink("b", "tt"),
        ]
        body = one_cell(nodes, links, "tt")
        g = plan_guide(body)
        assert g["found"] is True
        assert g["command_count"] == 1
        visited = {w["node_id"] for w in g["route"]}
        assert "b" in visited and "a" not in visited
        assert g["total_length"] == pytest.approx(0.4 + 2 * (0.4242641), abs=1e-5)


# --------------------------------------------------------------------------- #
# /api/guide HTTP 接口
# --------------------------------------------------------------------------- #


def _post_guide(payload):
    resp = client.post("/api/guide", json=payload)
    assert resp.status_code == 200, resp.text
    return resp.json()


class TestGuideAPI:
    def test_submit_real_solve_result_success(self):
        solve_req = json.loads((EXAMPLES / "feasible_min_cost.json").read_text())
        solved = client.post("/api/solve", json=solve_req).json()
        assert solved["feasible"] is True
        out = _post_guide({**solved, "target": {"row": 1, "col": 0, "node_id": "n4"}})
        assert out["found"] is True
        assert out["command_count"] == 1
        assert out["commands"][0]["type"] == TURN_STRAIGHT

    def test_submit_real_solve_result_ambiguous(self):
        solve_req = json.loads((EXAMPLES / "feasible_min_cost.json").read_text())
        solved = client.post("/api/solve", json=solve_req).json()
        out = _post_guide({**solved, "target": {"row": 1, "col": 1, "node_id": "n3"}})
        assert out["found"] is False
        assert out["error_type"] == ERROR_AMBIGUOUS

    def test_nested_solution_wrapper_and_cell_array_ref(self):
        payload = json.loads((EXAMPLES / "guide_junction_from_north.json").read_text())
        wrapped = {
            "solution": {k: v for k, v in payload.items() if k != "target"},
            "target": {"cell": [1, 2], "id": "p"},
        }
        out = _post_guide(wrapped)
        assert out["found"] is True
        assert out["command_count"] == 1
        assert out["commands"][0]["type"] == TURN_LEFT

    def test_raw_solve_request_without_plan_is_solved_first(self):
        req = json.loads((EXAMPLES / "feasible_min_cost.json").read_text())
        req["target"] = {"row": 1, "col": 0, "node_id": "n4"}
        out = _post_guide(req)
        assert out["found"] is True
        assert out["command_count"] == 1

    def test_alias_paths(self):
        payload = json.loads((EXAMPLES / "guide_junction_from_west.json").read_text())
        for path in ("/api/guide", "/api/directions", "/api/route", "/api/commands"):
            resp = client.post(path, json=payload)
            assert resp.status_code == 200
            assert resp.json()["found"] is True

    def test_docs_openapi_has_guide_examples(self):
        spec = client.get("/openapi.json").json()
        assert "/api/guide" in spec["paths"]
        rb = spec["paths"]["/api/guide"]["post"]["requestBody"]
        examples = rb["content"]["application/json"]["examples"]
        assert "junction_from_north" in examples
        assert "junction_from_west" in examples
        assert "GuideRequest" in spec["components"]["schemas"]

    def test_docs_page_rendered(self):
        resp = client.get("/docs")
        assert resp.status_code == 200
        assert "text/html" in resp.headers["content-type"]


@pytest.mark.parametrize(
    "filename,expected_found,expected_status",
    [
        ("guide_junction_from_north.json", True, "ok"),
        ("guide_junction_from_west.json", True, "ok"),
        ("guide_ambiguous.json", False, ERROR_AMBIGUOUS),
        ("guide_disconnected.json", False, ERROR_DISCONNECTED),
        ("guide_seam_pool_ambiguous.json", False, ERROR_AMBIGUOUS),
    ],
)
def test_builtin_guide_examples(filename, expected_found, expected_status):
    payload = json.loads((EXAMPLES / filename).read_text())
    g = plan_guide(payload)
    assert g["found"] is expected_found
    assert g["status"] == expected_status


def test_two_junction_samples_enter_same_fork_differently():
    north = plan_guide(
        json.loads((EXAMPLES / "guide_junction_from_north.json").read_text())
    )
    west = plan_guide(
        json.loads((EXAMPLES / "guide_junction_from_west.json").read_text())
    )
    jn, jw = north["commands"][0], west["commands"][0]
    # 同一个岔口坐标 (1.5,1.5)、同一个 j 节点，只是进入方向不同。
    assert (jn["location"]["x"], jn["location"]["y"]) == (1.5, 1.5)
    assert (jw["location"]["x"], jw["location"]["y"]) == (1.5, 1.5)
    assert jn["node_id"] == jw["node_id"] == "j"
    assert jn["type"] == TURN_LEFT
    assert jw["type"] == TURN_STRAIGHT
