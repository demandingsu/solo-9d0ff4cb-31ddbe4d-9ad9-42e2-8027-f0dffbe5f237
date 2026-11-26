"""生成 /docs 里 /api/guide 的内置样例。

所有 guide 样例的主体都是真实调用 /api/solve 得到的 feasible=true 响应，
再追加 target={row,col,node_id}，保证它们确实是“/api/solve 的可行结果”。

运行（在仓库根目录）：
    PYTHONPATH=<site-packages> python3 scripts/make_guide_examples.py
"""

from __future__ import annotations

import json
from pathlib import Path

from fastapi.testclient import TestClient

from app.main import app

ROOT = Path(__file__).resolve().parent.parent
EXAMPLES = ROOT / "examples"
client = TestClient(app)


def n(nid, x, y, connector=False, point=False):
    d = {"id": nid, "position": {"x": x, "y": y}, "is_connector": connector}
    return d


def link(a, b):
    return {"a": a, "b": b}


PANELS = {
    # 四出十字岔口（同一岔口本体，两个方向样例共用）。
    "JPLUS": {
        "id": "JPLUS", "price": 1,
        "nodes": [
            n("N", 0.5, 0.0, True), n("S", 0.5, 1.0, True),
            n("W", 0.0, 0.5, True), n("E", 1.0, 0.5, True),
            n("j", 0.5, 0.5),
        ],
        "links": [link("j", "N"), link("j", "S"), link("j", "W"), link("j", "E")],
        "point_ids": [],
    },
    "VSTRAIGHT": {
        "id": "VSTRAIGHT", "price": 1,
        "nodes": [n("t", 0.5, 0.0, True), n("b", 0.5, 1.0, True)],
        "links": [link("t", "b")], "point_ids": [],
    },
    "HSTRAIGHT": {
        "id": "HSTRAIGHT", "price": 1,
        "nodes": [n("l", 0.0, 0.5, True), n("r", 1.0, 0.5, True)],
        "links": [link("l", "r")], "point_ids": [],
    },
    "CAP_TOP": {
        "id": "CAP_TOP", "price": 1,
        "nodes": [n("top", 0.5, 0.0, True), n("p", 0.5, 0.5)],
        "links": [link("top", "p")], "point_ids": ["p"],
    },
    "CAP_BOTTOM": {
        "id": "CAP_BOTTOM", "price": 1,
        "nodes": [n("bot", 0.5, 1.0, True), n("p", 0.5, 0.5)],
        "links": [link("bot", "p")], "point_ids": ["p"],
    },
    "CAP_LEFT": {
        "id": "CAP_LEFT", "price": 1,
        "nodes": [n("left", 0.0, 0.5, True), n("p", 0.5, 0.5)],
        "links": [link("left", "p")], "point_ids": ["p"],
    },
    "CAP_RIGHT": {
        "id": "CAP_RIGHT", "price": 1,
        "nodes": [n("right", 1.0, 0.5, True), n("p", 0.5, 0.5)],
        "links": [link("right", "p")], "point_ids": ["p"],
    },
    "BLANK": {
        "id": "BLANK", "price": 1,
        "nodes": [n("o", 0.5, 0.5)], "links": [], "point_ids": [],
    },
    # 歧义板：入口下到 j 后有两条都落在“右转”区的左/右出口。
    "AMB": {
        "id": "AMB", "price": 1,
        "nodes": [
            n("t", 0.5, 0.0, True), n("j", 0.5, 0.45),
            n("a", 0.15, 0.60), n("b", 0.10, 0.80),
        ],
        "links": [link("t", "j"), link("j", "a"), link("j", "b")],
        "point_ids": ["b"],
    },
    # 通板 + 孤立节点 q：求解可行，但指路口令到 q 凸线不通。
    "ISO": {
        "id": "ISO", "price": 1,
        "nodes": [
            n("t", 0.5, 0.0, True), n("p", 0.5, 0.5), n("q", 0.2, 0.2),
        ],
        "links": [link("t", "p")], "point_ids": ["p"],
    },
}


def cell(r, c, pid):
    return {"row": r, "col": c, "must_replace": True, "candidates": [pid]}


def solve_and_dump(solve_req: dict, target: dict, out_name: str) -> dict:
    resp = client.post("/api/solve", json=solve_req)
    body = resp.json()
    if not body.get("feasible"):
        raise SystemExit(f"solve not feasible for {out_name}: {body.get('reason')}")
    guide_body = dict(body)
    guide_body["target"] = target
    path = EXAMPLES / out_name
    path.write_text(
        json.dumps(guide_body, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print("wrote", path)
    return guide_body


def junction_grid(entrance, north_panel, west_panel):
    cells = [
        cell(0, 0, "BLANK"), cell(0, 1, north_panel), cell(0, 2, "BLANK"),
        cell(1, 0, west_panel), cell(1, 1, "JPLUS"), cell(1, 2, "CAP_LEFT"),
        cell(2, 0, "BLANK"), cell(2, 1, "CAP_TOP"), cell(2, 2, "BLANK"),
    ]
    return {
        "rows": 3, "cols": 3,
        "entrance": entrance,
        "must_reach": [{"x": 2.5, "y": 1.5}],
        "panels": PANELS, "cells": cells,
    }


def main() -> None:
    east_target = {"row": 1, "col": 2, "node_id": "p"}

    # A：从北侧进入同一十字岔口，走东侧出口 -> 左转。
    solve_and_dump(
        junction_grid({"x": 1.5, "y": 0}, "VSTRAIGHT", "CAP_RIGHT"),
        east_target,
        "guide_junction_from_north.json",
    )
    # B：从西侧进入同一个十字岔口，仍走东侧出口 -> 直行。
    solve_and_dump(
        junction_grid({"x": 0, "y": 1.5}, "CAP_BOTTOM", "HSTRAIGHT"),
        east_target,
        "guide_junction_from_west.json",
    )

    # 歧义样例。
    amb_req = {
        "rows": 1, "cols": 1,
        "entrance": {"x": 0.5, "y": 0},
        "must_reach": [{"x": 0.1, "y": 0.8}],
        "panels": {"AMB": PANELS["AMB"]},
        "cells": [cell(0, 0, "AMB")],
    }
    solve_and_dump(
        amb_req, {"row": 0, "col": 0, "node_id": "b"},
        "guide_ambiguous.json",
    )

    # 凸线不通样例（求解本身可行，q 是板上未接线节点）。
    iso_req = {
        "rows": 1, "cols": 1,
        "entrance": {"x": 0.5, "y": 0},
        "must_reach": [{"x": 0.5, "y": 0.5}],
        "panels": {"ISO": PANELS["ISO"]},
        "cells": [cell(0, 0, "ISO")],
    }
    solve_and_dump(
        iso_req, {"row": 0, "col": 0, "node_id": "q"},
        "guide_disconnected.json",
    )

    # 直接提交内置 feasible_min_cost 的 /api/solve 结果，指向 BR 展点 n3：
    # 接缝两侧出口合并后，首个“左转”对应两个出口 -> 歧义。
    feasible_req = json.loads((EXAMPLES / "feasible_min_cost.json").read_text("utf-8"))
    resp = client.post("/api/solve", json=feasible_req)
    body = resp.json()
    if not body.get("feasible"):
        raise SystemExit("feasible_min_cost unexpectedly infeasible")
    guide_body = dict(body)
    guide_body["target"] = {"row": 1, "col": 1, "node_id": "n3"}
    (EXAMPLES / "guide_seam_pool_ambiguous.json").write_text(
        json.dumps(guide_body, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print("wrote guide_seam_pool_ambiguous.json")


if __name__ == "__main__":
    main()
