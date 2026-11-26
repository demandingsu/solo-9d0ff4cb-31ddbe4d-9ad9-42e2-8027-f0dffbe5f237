"""FastAPI 入口：换板试算接口、指路口令接口与 /docs 文档。"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse

from .guide import plan_guide
from .models import (
    CellPlan,
    ChosenPanel,
    GlobalLink,
    GlobalNode,
    GuideResponseDoc,
    Position,
    SolveRequest,
    SolveResponse,
)
from .solver import COORD_QUANTUM, Solver

_EXAMPLES_DIR = Path(__file__).resolve().parent.parent / "examples"

app = FastAPI(
    title="触摸导览图换板试算服务",
    version="1.0.0",
    description=(
        "录入 3 行 4 列以内的导览图、必换位置、指定入口与必达展点，"
        "在满足接缝接头逐一对齐、外缘仅留入口、入口可达全部必达展点的前提下，"
        "求更换费最低的逐格用板方案。\n\n"
        "在本页下方 `/api/solve` 中可直接用示例请求试算；"
        "得到 feasible=true 的结果后，可把整个响应提交给 `/api/guide` 生成指路口令。"
    ),
)

# /docs 里 /api/guide 的可选样例：key、下拉名称、文件名。
_GUIDE_EXAMPLE_FILES: list[tuple[str, str, str]] = [
    (
        "junction_from_north",
        "岔口样例①：从北侧进入同一岔口，走东侧出口=左转",
        "guide_junction_from_north.json",
    ),
    (
        "junction_from_west",
        "岔口样例②：从西侧进入同一岔口，同一东侧出口=直行",
        "guide_junction_from_west.json",
    ),
    (
        "seam_pool_ambiguous",
        "接缝两侧出口合并后口令歧义（可行样例 + BR 展点 n3）",
        "guide_seam_pool_ambiguous.json",
    ),
    ("ambiguous", "找不到路线：口令有歧义", "guide_ambiguous.json"),
    ("disconnected", "找不到路线：凸线不通", "guide_disconnected.json"),
]


def _load_guide_examples() -> dict[str, Any]:
    examples: dict[str, Any] = {}
    for key, summary, filename in _GUIDE_EXAMPLE_FILES:
        try:
            value = json.loads((_EXAMPLES_DIR / filename).read_text("utf-8"))
        except (FileNotFoundError, json.JSONDecodeError):
            continue
        examples[key] = {"summary": summary, "value": value}
    return examples


def _guide_openapi_extra() -> dict[str, Any]:
    return {
        "requestBody": {
            "required": True,
            "content": {
                "application/json": {
                    "schema": {"$ref": "#/components/schemas/GuideRequest"},
                    "examples": _load_guide_examples(),
                }
            },
        }
    }


def _round_pos(x: float, y: float) -> Position:
    return Position(x=round(x, COORD_QUANTUM), y=round(y, COORD_QUANTUM))


def _build_plan(req: SolveRequest, choices: list[str]) -> list[CellPlan]:
    plan: list[CellPlan] = []
    for r in range(req.rows):
        for c in range(req.cols):
            idx = r * req.cols + c
            pid = choices[idx]
            cell = next(
                cell for cell in req.cells if cell.row == r and cell.col == c
            )
            panel = req.panels[pid]
            is_old = (not cell.must_replace) and pid == cell.old_panel
            nodes = [
                GlobalNode(
                    cell_row=r,
                    cell_col=c,
                    local_id=n.id,
                    global_position=_round_pos(c + n.position.x, r + n.position.y),
                    is_connector=n.is_connector,
                    is_point=n.id in panel.point_ids,
                )
                for n in panel.nodes
            ]
            links = [GlobalLink(a_local_id=lk.a, b_local_id=lk.b) for lk in panel.links]
            plan.append(
                CellPlan(
                    row=r,
                    col=c,
                    panel_id=pid,
                    choice="old" if is_old else "spare",
                    price=0.0 if is_old else panel.price,
                    nodes=nodes,
                    links=links,
                    point_ids=list(panel.point_ids),
                )
            )
    return plan


def _reachable_points(req: SolveRequest, choices: list[str]) -> tuple[list, list]:
    """对成功方案再跑一次连通分析，返回可达/不可达必达展点。"""
    # 复用求解器内部 DSU：重新构造并一次性放置全部板。
    from .solver import _RollbackDSU, _q  # noqa: WPS437

    dsu = _RollbackDSU()
    coord_buckets: dict[tuple, list[tuple]] = {}

    for r in range(req.rows):
        for c in range(req.cols):
            panel = req.panels[choices[r * req.cols + c]]
            for n in panel.nodes:
                dsu.add((r, c, n.id))
            for lk in panel.links:
                dsu.union((r, c, lk.a), (r, c, lk.b))
            for n in panel.nodes:
                if not n.is_connector:
                    continue
                lx, ly = _q(n.position.x), _q(n.position.y)
                gkey = (_q(c + lx), _q(r + ly))
                coord_buckets.setdefault(gkey, []).append((r, c, n.id))
    for bucket in coord_buckets.values():
        first = bucket[0]
        for other in bucket[1:]:
            dsu.union(first, other)

    # 入口节点。
    ex, ey = _q(req.entrance.x), _q(req.entrance.y)
    ent_roots = {dsu.find(k) for k in coord_buckets.get((ex, ey), [])}

    reachable, unreachable = [], []
    for p in req.must_reach:
        r = min(max(int(p.y), 0), req.rows - 1)
        c = min(max(int(p.x), 0), req.cols - 1)
        lx, ly = _q(p.x - c), _q(p.y - r)
        panel = req.panels[choices[r * req.cols + c]]
        node_key = None
        for n in panel.nodes:
            if n.id in panel.point_ids and (
                _q(n.position.x), _q(n.position.y)
            ) == (lx, ly):
                node_key = (r, c, n.id)
                break
        if node_key is not None and dsu.find(node_key) in ent_roots:
            reachable.append(_round_pos(p.x, p.y))
        else:
            unreachable.append(_round_pos(p.x, p.y))
    return reachable, unreachable


@app.get("/health", tags=["系统"])
def health() -> dict[str, str]:
    return {"status": "ok"}


@app.post("/api/solve", response_model=SolveResponse, tags=["换板试算"])
def solve(req: SolveRequest) -> Any:
    solver = Solver(req)
    result = solver.solve()

    if not result["feasible"]:
        reachable, unreachable = [], []
        # 若存在走到叶节点的完整组合（如仅因展点不可达而失败），
        # 回显其连通分析，便于前端在图面上标注。
        if result.get("last_leaf_choices") is not None:
            reachable, unreachable = _reachable_points(
                req, result["last_leaf_choices"]
            )
        return SolveResponse(
            feasible=False,
            reason=result["reason"],
            entrance=req.entrance,
            must_reach=list(req.must_reach),
            reachable_points=reachable,
            unreachable_points=unreachable,
            diagnostics=result["stats"],
        )

    choices = result["choices"]
    plan = _build_plan(req, choices)
    reachable, unreachable = _reachable_points(req, choices)
    return SolveResponse(
        feasible=True,
        total_cost=round(float(result["total_cost"]), 2),
        entrance=req.entrance,
        must_reach=list(req.must_reach),
        reachable_points=reachable,
        unreachable_points=unreachable,
        plan=plan,
        diagnostics=result["stats"],
    )


@app.post(
    "/api/guide",
    tags=["指路口令"],
    response_model=GuideResponseDoc,
    openapi_extra=_guide_openapi_extra(),
    summary="根据 /api/solve 可行结果生成最少条数的指路口令",
)
@app.post("/api/directions", tags=["指路口令"], include_in_schema=False)
@app.post("/api/direction", tags=["指路口令"], include_in_schema=False)
@app.post("/api/route", tags=["指路口令"], include_in_schema=False)
@app.post("/api/routes", tags=["指路口令"], include_in_schema=False)
@app.post("/api/path", tags=["指路口令"], include_in_schema=False)
@app.post("/api/commands", tags=["指路口令"], include_in_schema=False)
@app.post("/api/command", tags=["指路口令"], include_in_schema=False)
@app.post("/api/voice", tags=["指路口令"], include_in_schema=False)
@app.post("/api/navigation", tags=["指路口令"], include_in_schema=False)
@app.post("/api/navigate", tags=["指路口令"], include_in_schema=False)
@app.post("/api/voice-guide", tags=["指路口令"], include_in_schema=False)
@app.post("/api/voice_guide", tags=["指路口令"], include_in_schema=False)
@app.post("/api/guide/plan", tags=["指路口令"], include_in_schema=False)
@app.post("/api/guide/route", tags=["指路口令"], include_in_schema=False)
@app.post("/api/guide/directions", tags=["指路口令"], include_in_schema=False)
@app.post("/api/guide/commands", tags=["指路口令"], include_in_schema=False)
@app.post("/api/guide-commands", tags=["指路口令"], include_in_schema=False)
@app.post("/api/voice/commands", tags=["指路口令"], include_in_schema=False)
@app.post("/api/solve/guide", tags=["指路口令"], include_in_schema=False)
@app.post("/api/solve/directions", tags=["指路口令"], include_in_schema=False)
@app.post("/api/solve/commands", tags=["指路口令"], include_in_schema=False)
async def guide_api(request: Request) -> Any:
    """提交 /api/solve 的 feasible=true 响应，并在 target 中用
    `{row, col, node_id}` 指定展点。

    运行时直接解析原始 JSON 并做宽松归一化：支持把 solve 结果包在
    `solution` / `result` / `solve_result` 等字段里，target 也可用
    `point` / `exhibit` 等别名。
    """
    try:
        raw = await request.json()
    except Exception:
        return JSONResponse(
            status_code=400,
            content={
                "found": False,
                "feasible": False,
                "status": "invalid_json",
                "error_type": "invalid_request",
                "reason": "请求体不是合法 JSON。",
                "commands": [],
            },
        )
    try:
        return plan_guide(raw)
    except Exception as exc:  # 兜底：任何规划异常都返回结构化结果而非裸 500。
        return JSONResponse(
            status_code=500,
            content={
                "found": False,
                "feasible": False,
                "status": "internal_error",
                "error_type": "internal_error",
                "reason": f"指路口令规划失败: {exc!r}",
                "commands": [],
            },
        )


def _custom_openapi() -> dict[str, Any]:
    if app.openapi_schema is not None:
        return app.openapi_schema
    from fastapi.openapi.utils import get_openapi

    schema = get_openapi(
        title=app.title,
        version=app.version,
        description=app.description,
        routes=app.routes,
    )
    from .models import GuideRequestDoc

    components = schema.setdefault("components", {}).setdefault("schemas", {})
    req_schema = GuideRequestDoc.model_json_schema(
        ref_template="#/components/schemas/{model}"
    )
    defs = req_schema.pop("$defs", {})
    components.setdefault("GuideRequest", req_schema)
    for name, definition in defs.items():
        components.setdefault(name, definition)
    app.openapi_schema = schema
    return schema


app.openapi = _custom_openapi  # type: ignore[method-assign]


@app.exception_handler(Exception)
async def unhandled_exception_handler(_request, exc: Exception) -> JSONResponse:
    """兜底，保证异常时返回结构化 JSON 而不是裸 500。"""
    return JSONResponse(
        status_code=500,
        content={"feasible": False, "reason": f"服务器内部错误: {exc!r}"},
    )
