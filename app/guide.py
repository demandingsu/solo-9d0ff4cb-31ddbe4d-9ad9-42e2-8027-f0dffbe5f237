"""指路口令规划。

输入是 ``/api/solve`` 的可行结果（含逐格 ``plan``：节点全局坐标与板内连线），
再用「板格 row/col + 节点编号 node_id」指定一个展点。

几何与拼合规则
==============
* 板内每条 link 当成一条**非零长直线凸线**：长度为 0（两端坐标重合）的连线
  不参与指路（无法定义方向）。
* 跨板**只拼合内接缝上两两相对的接头**：根据接头位于板的哪条边，找相邻格
  对侧边上同接缝坐标的接头，配成零长度接缝。不会因为两个节点全局坐标相同
  就自动合并——其余同址节点（例如接缝两侧的非接头节点）仍然各自保留。
* 一对相对接头被压缩成同一个「岔口簇」：接缝本身没有方向，访客跨过接缝后，
  要把接缝两侧板上的出口放在一起判断。

走法与口令
==========
* 访客从入口沿外缘法线**垂直朝图内**起步。
* 到达一个岔口簇时，先排除来路那条线；只剩一个出口就直接沿线走，不发口令。
* 还有多个出口时，按当前前进方向给每个出口归类：
  偏角绝对值 <= 30° 为 ``straight``（直行），约 180° 为 ``uturn``（掉头），
  其余按有符号偏角分 ``left`` / ``right``。
* 同一句口令（同一类别）若对应两个或更多出口，则这句口令不能唯一指明出口，
  该走法不可用。

优化目标是字典序：**口令条数最少 -> 凸线总长度最短**。

找不到可指引路线时区分：
* ``disconnected``：凸线 + 内接缝几何上根本不通；
* ``ambiguous``：几何上可达，但所有走法都必然在某个岔口遇到歧义口令。

坐标沿用项目约定：x 向右、y 向下。因此有符号偏角
``atan2(cross(h, e), dot(h, e))`` 为正时表示视觉上顺时针，即行路人的
**右转**；为负是左转。
"""

from __future__ import annotations

import math
from typing import Any, Optional

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------

TURN_LEFT = "left"
TURN_STRAIGHT = "straight"
TURN_RIGHT = "right"
TURN_UTURN = "uturn"

TURN_CODES = (TURN_LEFT, TURN_STRAIGHT, TURN_RIGHT, TURN_UTURN)

ZH_COMMAND = {
    TURN_LEFT: "左转",
    TURN_STRAIGHT: "直行",
    TURN_RIGHT: "右转",
    TURN_UTURN: "掉头",
}

#: 直行阈值（含）。
STRAIGHT_ANGLE = 30.0
#: 角度比较容差（度），只吸收浮点误差，不会吞掉真实的相邻角度。
ANGLE_EPS = 1e-6
COORD_Q = 9
COORD_EPS = 1e-8
#: 长度平方小于该值视为零长连线。
ZERO_LEN_SQ = 1e-18

ERROR_DISCONNECTED = "disconnected"
ERROR_AMBIGUOUS = "ambiguous"
ERROR_TARGET_NOT_FOUND = "target_not_found"
ERROR_ENTRANCE_NOT_FOUND = "entrance_not_found"
ERROR_INVALID = "invalid_request"


def _q(v: Any) -> float:
    return round(float(v), COORD_Q)


def _coord_key(x: float, y: float) -> tuple[float, float]:
    return (_q(x), _q(y))


# ---------------------------------------------------------------------------
# 入参兜底解析：不强依赖固定嵌套，尽量从各种合理提交形状里找到 plan/target
# ---------------------------------------------------------------------------

_PLAN_CONTAINER_KEYS = (
    "solution",
    "solve_result",
    "solve_response",
    "result",
    "response",
    "data",
    "solve",
)
_TARGET_KEYS = (
    "target",
    "target_point",
    "target_node",
    "exhibit",
    "exhibit_point",
    "destination",
    "point",
    "to",
)
_NODE_ID_KEYS = (
    "node_id", "local_id", "id", "node", "nodeId", "localId", "point_id", "pointId"
)
_ROW_KEYS = ("row", "cell_row", "r", "row_index", "rowIndex")
_COL_KEYS = ("col", "column", "cell_col", "c", "col_index", "colIndex")


def _first_key(d: dict, keys: tuple[str, ...]) -> Any:
    for k in keys:
        if k in d and d[k] is not None:
            return d[k]
    return None


def _looks_like_plan_list(value: Any) -> bool:
    return (
        isinstance(value, list)
        and len(value) > 0
        and all(
            isinstance(item, dict)
            and isinstance(item.get("nodes"), list)
            and (
                "links" in item
                or "row" in item
                or "cell_row" in item
            )
            for item in value
        )
    )


def _find_plan_dict(raw: Any) -> Optional[dict]:
    """找到“像 /api/solve 成功响应”的那一层 dict（含 plan 列表）。"""
    if isinstance(raw, dict):
        plan = raw.get("plan")
        if _looks_like_plan_list(plan):
            return raw
        for k in _PLAN_CONTAINER_KEYS:
            sub = raw.get(k)
            if isinstance(sub, dict) and _looks_like_plan_list(sub.get("plan")):
                return sub
        # 再递归一层，兼容任意包装名。
        for value in raw.values():
            if isinstance(value, dict):
                found = _find_plan_dict(value)
                if found is not None:
                    return found
        # plan 可能直接挂在某个非标准键下。
        for value in raw.values():
            if _looks_like_plan_list(value):
                return {"plan": value}
    return None


def _coerce_raw(payload: Any, target: Any = None) -> dict:
    """把各种提交形状归一化成 GuidePlanner 可用的 raw dict。"""
    if isinstance(payload, dict):
        raw = payload
    elif payload is not None:
        raw = {"plan": payload}
    else:
        raw = {}
    if target is not None:
        raw = dict(raw)
        raw["target"] = target

    if _find_plan_dict(raw) is not None:
        return raw
    # 原始 /api/solve 请求：先求解展开成 plan。
    if isinstance(raw.get("panels"), dict) and isinstance(raw.get("cells"), list):
        materialized = _materialize_from_solve_request(raw)
        if isinstance(materialized, dict) and materialized.get("found") is False:
            return materialized
        if materialized is not None:
            return materialized
    # 顶层直接就是一张 nodes/links 图（只在根上这么认，避免把单个 panel 误判）。
    if isinstance(raw.get("nodes"), list) and isinstance(raw.get("links"), list):
        return {
            "plan": [raw],
            "entrance": raw.get("entrance"),
            "rows": raw.get("rows"),
            "cols": raw.get("cols"),
            "target": raw.get("target"),
        }
    return raw


def _parse_target_ref(raw: dict, solve_dict: Optional[dict]) -> Optional[tuple[int, int, str]]:
    candidates: list[Any] = []
    for k in _TARGET_KEYS:
        if raw.get(k) is not None:
            candidates.append(raw[k])
    # target 也可能和 solve 结果一起被包在同一层。
    if solve_dict is not None and solve_dict is not raw:
        for k in _TARGET_KEYS:
            if solve_dict.get(k) is not None:
                candidates.append(solve_dict[k])
    # 平铺的 row/col/node_id。
    candidates.append(raw)

    for cand in candidates:
        ref = _coerce_ref(cand)
        if ref is not None:
            return ref
    # targets/points 列表：单个时也接受。
    for list_key in ("targets", "points", "exhibits", "point_ids", "node_ids"):
        lst = raw.get(list_key)
        if isinstance(lst, list) and len(lst) == 1:
            ref = _coerce_ref(lst[0])
            if ref is not None:
                return ref
            # point_ids 可能只是字符串编号，此时行/格取 target 容器或平铺字段。
            if isinstance(lst[0], str):
                r = _first_key(raw, _ROW_KEYS)
                c = _first_key(raw, _COL_KEYS)
                if r is not None and c is not None:
                    return int(r), int(c), lst[0]
    return None


def _coerce_ref(cand: Any) -> Optional[tuple[int, int, str]]:
    if isinstance(cand, str):
        # 形如 "1,2,n3" / "(1,2,n3)" 的兜底。
        parts = [p.strip() for p in cand.strip("()（）").split(",")]
        if len(parts) == 3:
            try:
                return int(parts[0]), int(parts[1]), parts[2]
            except ValueError:
                return None
        return None
    if not isinstance(cand, dict):
        return None
    node_id = _first_key(cand, _NODE_ID_KEYS)
    row = _first_key(cand, _ROW_KEYS)
    col = _first_key(cand, _COL_KEYS)
    # cell: [r, c] 或 cell: {row, col}
    cell = cand.get("cell")
    if row is None and isinstance(cell, dict):
        row = _first_key(cell, _ROW_KEYS)
    if col is None and isinstance(cell, dict):
        col = _first_key(cell, _COL_KEYS)
    if (row is None or col is None) and isinstance(cell, (list, tuple)) and len(cell) >= 2:
        row = row if row is not None else cell[0]
        col = col if col is not None else cell[1]
    if node_id is None or row is None or col is None:
        return None
    try:
        return int(row), int(col), str(node_id)
    except (TypeError, ValueError):
        return None


# ---------------------------------------------------------------------------
# 几何
# ---------------------------------------------------------------------------


def classify_turn(
    hx: float, hy: float, ex: float, ey: float
) -> tuple[str, float, float]:
    """按前进方向向量 (hx, hy) 给出口向量 (ex, ey) 归类。

    返回 (类别, 有符号偏角 degrees [-180,180], 无符号偏角 [0,180])。
    坐标 y 向下：有符号偏角为正 -> 视觉顺时针 -> 右转；负 -> 左转。
    """
    hn = math.hypot(hx, hy)
    en = math.hypot(ex, ey)
    hx, hy = hx / hn, hy / hn
    ex, ey = ex / en, ey / en
    dot = max(-1.0, min(1.0, hx * ex + hy * ey))
    cross = hx * ey - hy * ex
    signed = math.degrees(math.atan2(cross, dot))
    delta = abs(signed)
    if delta <= STRAIGHT_ANGLE + ANGLE_EPS:
        return TURN_STRAIGHT, signed, delta
    if delta >= 180.0 - max(ANGLE_EPS, 1e-4):
        return TURN_UTURN, signed, delta
    if signed < 0:
        return TURN_LEFT, signed, delta
    return TURN_RIGHT, signed, delta


def inward_heading(
    entrance_x: float,
    entrance_y: float,
    rows: int,
    cols: int,
) -> tuple[float, float]:
    """入口所在外缘的垂直朝内方向。边界判定顺序与求解器保持一致。"""
    if abs(entrance_y) <= COORD_EPS:
        return 0.0, 1.0  # 上缘，朝下
    if abs(entrance_y - rows) <= COORD_EPS:
        return 0.0, -1.0  # 下缘，朝上
    if abs(entrance_x) <= COORD_EPS:
        return 1.0, 0.0  # 左缘，朝右
    return -1.0, 0.0  # 右缘，朝左


# ---------------------------------------------------------------------------
# 规划器
# ---------------------------------------------------------------------------


class _Edge:
    __slots__ = ("eid", "u", "v", "length", "panel_id", "row", "col")

    def __init__(self, eid: int, u: tuple, v: tuple, length: float,
                 panel_id: str, row: int, col: int) -> None:
        self.eid = eid
        self.u = u
        self.v = v
        self.length = length
        self.panel_id = panel_id
        self.row = row
        self.col = col


class GuidePlanner:
    """从一份 /api/solve 可行结果构造指路图并求最优口令路线。"""

    def __init__(self, payload: Any = None, target: Any = None, **_kw: Any) -> None:
        self.raw = _coerce_raw(payload, target)
        # 求解失败的物化结果直接作为 solve_dict=None 的错误体保留。
        if self.raw.get("found") is False and "plan" not in self.raw:
            self.solve_dict = None
            self._prefab_error: Optional[dict] = self.raw
        else:
            self._prefab_error = None
            self.solve_dict = _find_plan_dict(self.raw)
        self.plan_items: list[dict] = (
            list(self.solve_dict["plan"]) if self.solve_dict else []
        )

        self.nodes: dict[tuple, dict] = {}
        self.edges: list[_Edge] = []
        self.key_edges: dict[tuple, list[int]] = {}
        self.cell_connectors: dict[tuple[int, int], dict[tuple[float, float], tuple]] = {}
        self.seam_pairs: list[tuple[tuple, tuple]] = []
        self.seam_keys: set[tuple] = set()
        # 长度为 0 的板内连线：方向无意义，但两端是同址点，做透明合并。
        self.zero_pairs: list[tuple[tuple, tuple]] = []
        # 完全重复的连线只算同一条物理凸线/出口。
        self.seen_link_pairs: set[tuple[tuple, tuple]] = set()

        self.cluster_of: dict[tuple, tuple] = {}
        self.cluster_members: dict[tuple, list[tuple]] = {}
        self.cluster_pos: dict[tuple, tuple[float, float]] = {}
        self.cluster_edges: dict[tuple, list[int]] = {}

        self.rows = 1
        self.cols = 1
        self.entrance_pos: Optional[tuple[float, float]] = None

    # ------------------------------------------------------------- 构造
    def build(self) -> Optional[dict]:
        """构造图；若入参本身不合法，返回错误 dict，否则 None。"""
        if getattr(self, "_prefab_error", None) is not None:
            return self._prefab_error
        if not self.solve_dict or not self.plan_items:
            return self._failure(
                ERROR_INVALID,
                "缺少 /api/solve 可行结果中的 plan（逐格用板与节点连线），"
                "请先以 feasible=true 的 /api/solve 响应作为请求体。",
            )

        self.rows = int(self.raw.get("rows") or self.solve_dict.get("rows") or 0)
        self.cols = int(self.raw.get("cols") or self.solve_dict.get("cols") or 0)
        max_r = max_c = -1
        for item in self.plan_items:
            r = int(item.get("row", item.get("cell_row", 0)))
            c = int(item.get("col", item.get("cell_col", 0)))
            max_r, max_c = max(max_r, r), max(max_c, c)
            self._index_item(item, r, c)
        if self.rows <= 0:
            self.rows = max_r + 1
        if self.cols <= 0:
            self.cols = max_c + 1

        ent = _first_key(self.solve_dict, ("entrance",)) or self.raw.get("entrance")
        if isinstance(ent, dict) and ent.get("x") is not None:
            self.entrance_pos = (float(ent["x"]), float(ent["y"]))

        self._pair_seams()
        self._build_clusters()
        return None

    def _node_position(self, n: dict, r: int, c: int) -> Optional[tuple[float, float]]:
        gp = n.get("global_position") or n.get("globalPosition")
        if isinstance(gp, dict) and gp.get("x") is not None:
            return float(gp["x"]), float(gp["y"])
        pos = n.get("position")
        if isinstance(pos, dict) and pos.get("x") is not None:
            x, y = float(pos["x"]), float(pos["y"])
            # 没有 global_position 时，若坐标落在格内 [0,1]，视为局部坐标。
            if -COORD_EPS <= x <= 1 + COORD_EPS and -COORD_EPS <= y <= 1 + COORD_EPS:
                return c + x, r + y
            return x, y
        return None

    def _index_item(self, item: dict, r: int, c: int) -> None:
        panel_id = str(item.get("panel_id", item.get("panelId", "")))
        for n in item.get("nodes", []) or []:
            lid = _first_key(n, _NODE_ID_KEYS)
            if lid is None:
                continue
            nr = int(n.get("cell_row", n.get("row", r)))
            nc = int(n.get("cell_col", n.get("col", c)))
            key = (nr, nc, str(lid))
            pos = self._node_position(n, nr, nc)
            if pos is None:
                continue
            is_conn = bool(n.get("is_connector", n.get("connector", False)))
            self.nodes[key] = {
                "key": key,
                "pos": pos,
                "connector": is_conn,
                "is_point": bool(n.get("is_point", False)),
                "panel_id": panel_id,
            }
            if is_conn:
                lx, ly = pos[0] - nc, pos[1] - nr
                self.cell_connectors.setdefault((nr, nc), {})[
                    _coord_key(lx, ly)
                ] = key

        id_by_local: dict[str, tuple] = {}
        for n in item.get("nodes", []) or []:
            lid = _first_key(n, _NODE_ID_KEYS)
            if lid is not None:
                nr = int(n.get("cell_row", n.get("row", r)))
                nc = int(n.get("cell_col", n.get("col", c)))
                id_by_local[str(lid)] = (nr, nc, str(lid))

        for lk in item.get("links", []) or []:
            a = lk.get("a_local_id", lk.get("a", lk.get("from")))
            b = lk.get("b_local_id", lk.get("b", lk.get("to")))
            if a is None or b is None:
                continue
            u = id_by_local.get(str(a), (r, c, str(a)))
            v = id_by_local.get(str(b), (r, c, str(b)))
            if u not in self.nodes or v not in self.nodes or u == v:
                continue
            pair = (min(u, v), max(u, v))
            if pair in self.seen_link_pairs:
                continue
            self.seen_link_pairs.add(pair)
            pu, pv = self.nodes[u]["pos"], self.nodes[v]["pos"]
            length = math.hypot(pv[0] - pu[0], pv[1] - pu[1])
            if length * length <= ZERO_LEN_SQ:
                # 零长直线没有可行走方向，只把两个同址端点透明并起来。
                self.zero_pairs.append((u, v))
                continue
            eid = len(self.edges)
            self.edges.append(_Edge(eid, u, v, length, panel_id, r, c))
            self.key_edges.setdefault(u, []).append(eid)
            self.key_edges.setdefault(v, []).append(eid)

    # ------------------------------------------------------------- 接缝
    def _pair_seams(self) -> None:
        seen: set[frozenset] = set()
        self.seam_keys: set[tuple] = set()
        for (r, c), conn_map in self.cell_connectors.items():
            for (lx, ly), key in conn_map.items():
                sides = self._edge_sides(lx, ly)
                for side in sides:
                    other = self._opposing_connector(r, c, lx, ly, side)
                    if other is None:
                        continue
                    token = frozenset((key, other))
                    if token in seen:
                        continue
                    seen.add(token)
                    self.seam_pairs.append((key, other))
                    self.seam_keys.add(key)
                    self.seam_keys.add(other)

    @staticmethod
    def _edge_sides(lx: float, ly: float) -> list[str]:
        sides = []
        if abs(ly) <= COORD_EPS:
            sides.append("top")
        if abs(ly - 1.0) <= COORD_EPS:
            sides.append("bottom")
        if abs(lx) <= COORD_EPS:
            sides.append("left")
        if abs(lx - 1.0) <= COORD_EPS:
            sides.append("right")
        return sides

    def _opposing_connector(
        self, r: int, c: int, lx: float, ly: float, side: str
    ) -> Optional[tuple]:
        """找内接缝对侧板上相对的接头；外缘或无对应接头时返回 None。"""
        if side == "right":
            nr, nc, elx, ely = r, c + 1, 0.0, ly
        elif side == "left":
            nr, nc, elx, ely = r, c - 1, 1.0, ly
        elif side == "bottom":
            nr, nc, elx, ely = r + 1, c, lx, 0.0
        else:  # top
            nr, nc, elx, ely = r - 1, c, lx, 1.0
        if not (0 <= nr < self.rows and 0 <= nc < self.cols):
            return None  # 外缘：不拼合
        neighbor = self.cell_connectors.get((nr, nc), {})
        return neighbor.get(_coord_key(elx, ely))

    def _build_clusters(self) -> None:
        parent: dict[tuple, tuple] = {k: k for k in self.nodes}

        def find(k: tuple) -> tuple:
            root = k
            while parent[root] != root:
                root = parent[root]
            while parent[k] != root:
                parent[k], k = root, parent[k]
            return root

        def union(a: tuple, b: tuple) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                # 确定性：排序较小的当代表。
                if rb < ra:
                    ra, rb = rb, ra
                parent[rb] = ra

        for a, b in self.seam_pairs:
            if a in parent and b in parent:
                union(a, b)
        for a, b in self.zero_pairs:
            if a in parent and b in parent:
                union(a, b)

        groups: dict[tuple, list[tuple]] = {}
        for k in self.nodes:
            groups.setdefault(find(k), []).append(k)

        for cid, members in groups.items():
            members.sort()
            for k in members:
                self.cluster_of[k] = cid
            self.cluster_members[cid] = members
            xs = [self.nodes[k]["pos"][0] for k in members]
            ys = [self.nodes[k]["pos"][1] for k in members]
            # 接缝对坐标严格重合；取均值仅为稳妥。
            self.cluster_pos[cid] = (sum(xs) / len(xs), sum(ys) / len(ys))

        for e in self.edges:
            cu, cv = self.cluster_of[e.u], self.cluster_of[e.v]
            self.cluster_edges.setdefault(cu, []).append(e.eid)
            if cv != cu:
                self.cluster_edges.setdefault(cv, []).append(e.eid)
        for cid in self.cluster_members:
            self.cluster_edges.setdefault(cid, [])
            self.cluster_edges[cid].sort()

    # ------------------------------------------------------------- 引用/输出
    def _ref(self, key: tuple) -> dict:
        r, c, lid = key
        node = self.nodes.get(key)
        pos = node["pos"] if node else (0.0, 0.0)
        return {
            "row": r,
            "col": c,
            "node_id": lid,
            "local_id": lid,
            "id": lid,
            "global_position": {"x": _q(pos[0]), "y": _q(pos[1])},
            "position": {"x": _q(pos[0]), "y": _q(pos[1])},
        }

    def _cluster_refs(self, cid: tuple) -> list[dict]:
        return [self._ref(k) for k in self.cluster_members[cid]]

    def _primary_ref_key(self, cid: tuple, arrival_key: Optional[tuple]) -> tuple:
        if arrival_key is not None and self.cluster_of.get(arrival_key) == cid:
            return arrival_key
        return self.cluster_members[cid][0]

    # ------------------------------------------------------------- 入口/目标
    def _find_entrance_key(self) -> Optional[tuple]:
        if self.entrance_pos is None:
            return None
        ex, ey = self.entrance_pos
        want = _coord_key(ex, ey)
        # 优先接头。
        for key, node in self.nodes.items():
            if node["connector"] and _coord_key(*node["pos"]) == want:
                return key
        for key, node in self.nodes.items():
            if _coord_key(*node["pos"]) == want:
                return key
        return None

    def _find_target_key(self, ref: tuple[int, int, str]) -> Optional[tuple]:
        r, c, lid = ref
        key = (r, c, lid)
        return key if key in self.nodes else None

    def _parse_target_position(self) -> Optional[tuple[int, int, str]]:
        candidates: list[Any] = []
        for k in _TARGET_KEYS:
            if self.raw.get(k) is not None:
                candidates.append(self.raw[k])
        if self.solve_dict is not None:
            for k in _TARGET_KEYS:
                if self.solve_dict.get(k) is not None:
                    candidates.append(self.solve_dict[k])
        for cand in candidates:
            if isinstance(cand, dict) and cand.get("x") is not None and cand.get("y") is not None:
                want = _coord_key(float(cand["x"]), float(cand["y"]))
                for key, node in self.nodes.items():
                    if _coord_key(*node["pos"]) == want:
                        return key
        return None

    # ------------------------------------------------------------- 连通性
    def _graph_reachable(self, start_cid: tuple, target_cid: tuple) -> bool:
        seen = {start_cid}
        stack = [start_cid]
        while stack:
            cid = stack.pop()
            if cid == target_cid:
                return True
            for eid in self.cluster_edges.get(cid, []):
                e = self.edges[eid]
                nxt = self.cluster_of[e.v] if self.cluster_of[e.u] == cid else self.cluster_of[e.u]
                if nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        return False

    # ------------------------------------------------------------- 出口几何
    def _exit_info(self, cid: tuple, eid: int, heading: tuple[float, float]) -> dict:
        e = self.edges[eid]
        cu, cv = self.cluster_of[e.u], self.cluster_of[e.v]
        if cu == cid:
            dep, other = e.u, e.v
        else:
            dep, other = e.v, e.u
        dx = self.nodes[other]["pos"][0] - self.nodes[dep]["pos"][0]
        dy = self.nodes[other]["pos"][1] - self.nodes[dep]["pos"][1]
        norm = math.hypot(dx, dy)
        ux, uy = dx / norm, dy / norm
        cat, signed, delta = classify_turn(heading[0], heading[1], ux, uy)
        return {
            "edge_id": eid,
            "category": cat,
            "type": cat,
            "turn": cat,
            "direction": cat,
            "code": cat,
            "command": ZH_COMMAND[cat],
            "text": ZH_COMMAND[cat],
            "instruction": ZH_COMMAND[cat],
            "label": ZH_COMMAND[cat],
            "signed_angle": round(signed, 6),
            "angle": round(signed, 6),
            "turn_angle": round(signed, 6),
            "deflection": round(delta, 6),
            "angle_abs": round(delta, 6),
            "vector": {"x": round(ux, 9), "y": round(uy, 9)},
            "departure_ref": self._ref(dep),
            "to_ref": self._ref(other),
            "row": dep[0],
            "col": dep[1],
            "node_id": dep[2],
            "local_id": dep[2],
        }

    # ------------------------------------------------------------- 主规划
    def plan(self) -> dict:
        build_err = self.build()
        if build_err is not None:
            return build_err

        target_ref = _parse_target_ref(self.raw, self.solve_dict)
        target_key = self._find_target_key(target_ref) if target_ref else None
        if target_key is None:
            # 兜底：target 只给了全局坐标时，找同址节点。
            pos_ref = self._parse_target_position()
            if pos_ref is not None:
                target_ref = pos_ref
                target_key = self._find_target_key(target_ref)
        if target_ref is None or target_key is None:
            return self._failure(
                ERROR_TARGET_NOT_FOUND if target_ref is not None
                else ERROR_INVALID,
                (
                    f"指定的展点节点 板格({target_ref[0]},{target_ref[1]}) "
                    f"节点 {target_ref[2]!r} 不在提交的 plan 中。"
                    if target_ref is not None
                    else "请用 target={row, col, node_id} 按板格和节点编号指定要前往的展点。"
                ),
                target_ref=target_ref,
            )

        ent_key = self._find_entrance_key()
        if ent_key is None or self.entrance_pos is None:
            return self._failure(
                ERROR_ENTRANCE_NOT_FOUND,
                "在 plan 节点中找不到与 entrance 坐标重合的入口接头，"
                "无法垂直朝图内起步。",
                target_ref=target_ref,
            )

        rows, cols = self.rows, self.cols
        h0 = inward_heading(self.entrance_pos[0], self.entrance_pos[1], rows, cols)
        ent_cid = self.cluster_of[ent_key]
        target_cid = self.cluster_of[target_key]

        if not self._graph_reachable(ent_cid, target_cid):
            return self._disconnected_result(target_ref, target_key)

        strict = self._search(
            ent_cid, ent_key, h0, target_cid, strict_uniqueness=True
        )
        if strict is not None:
            return self._success_result(
                target_ref, target_key, strict, h0
            )

        # 几何可达但严格口令唯一性约束下无解 -> 歧义。
        relaxed = self._search(
            ent_cid, ent_key, h0, target_cid, strict_uniqueness=False
        )
        ambiguity = self._first_ambiguity(relaxed)
        return self._ambiguous_result(target_ref, target_key, ambiguity, relaxed)

    def _search(
        self,
        ent_cid: tuple,
        ent_key: tuple,
        h0: tuple[float, float],
        target_cid: tuple,
        strict_uniqueness: bool,
    ) -> Optional[dict]:
        """字典序 Dijkstra：(口令数, 凸线长度)。状态=(岔口簇, 来路 edge)。"""
        import heapq

        # best[state] = (commands, length)
        best: dict[tuple[tuple, Optional[int]], tuple[int, float]] = {
            (ent_cid, None): (0, 0.0)
        }
        seq = 0
        # (cmd, length, seq, cid, in_eid, heading, arrival_key,
        #  waypoints, segments, commands)
        heap: list[tuple] = [(
            0, 0.0, seq, ent_cid, None, h0, ent_key,
            [self._waypoint(ent_cid, ent_key, 0, 0.0, None)],
            [], [],
        )]

        while heap:
            cmd_n, total_len, _, cid, in_eid, heading, arrival_key, wps, segs, cmds = (
                heapq.heappop(heap)
            )
            state = (cid, in_eid)
            if best.get(state) is not None and (cmd_n, total_len) > best[state]:
                continue

            if cid == target_cid:
                return {
                    "commands": cmds,
                    "segments": segs,
                    "waypoints": wps,
                    "command_count": cmd_n,
                    "total_length": total_len,
                }

            exits = [
                self._exit_info(cid, eid, heading)
                for eid in self.cluster_edges.get(cid, [])
                if eid != in_eid
            ]
            exits.sort(key=lambda x: (x["category"], x["edge_id"]))
            if not exits:
                continue

            cat_members: dict[str, list[dict]] = {}
            for ex in exits:
                cat_members.setdefault(ex["category"], []).append(ex)

            multi = len(exits) >= 2
            for ex in exits:
                same = cat_members[ex["category"]]
                is_ambiguous = multi and len(same) > 1
                if strict_uniqueness and is_ambiguous:
                    continue

                add_cmd = 1 if multi else 0
                new_cmds = cmds
                new_wps = wps
                if multi:
                    cmd_obj = self._make_command(
                        len(cmds) + 1, cid, arrival_key, heading,
                        ex, exits, same, is_ambiguous,
                    )
                    new_cmds = cmds + [cmd_obj]

                eid = ex["edge_id"]
                e = self.edges[eid]
                cu = self.cluster_of[e.u]
                dep = e.u if cu == cid else e.v
                other = e.v if dep == e.u else e.u
                next_cid = self.cluster_of[other]

                seg = {
                    "edge_id": eid,
                    "row": e.row,
                    "col": e.col,
                    "panel_id": e.panel_id,
                    "length": round(e.length, 9),
                    "from": self._ref(dep),
                    "to": self._ref(other),
                }
                wp = self._waypoint(
                    next_cid, other, len(wps), total_len + e.length,
                    len(new_cmds) if multi else None,
                )

                ncmd = cmd_n + add_cmd
                nlen = total_len + e.length
                nstate = (next_cid, eid)
                prev = best.get(nstate)
                if prev is not None and (ncmd, nlen) >= prev:
                    continue
                best[nstate] = (ncmd, nlen)
                seq += 1
                heapq.heappush(heap, (
                    ncmd, nlen, seq, nstate[0], eid,
                    (ex["vector"]["x"], ex["vector"]["y"]), other,
                    wps + [wp], segs + [seg],
                    new_cmds,
                ))
        return None

    def _waypoint(
        self,
        cid: tuple,
        arrival_key: Optional[tuple],
        order: int,
        distance: float,
        command_index: Optional[int],
    ) -> dict:
        primary = self._primary_ref_key(cid, arrival_key)
        pos = self.cluster_pos[cid]
        return {
            "order": order,
            "cluster_id": f"{cid[0]}:{cid[1]}:{cid[2]}",
            "position": {"x": _q(pos[0]), "y": _q(pos[1])},
            "global_position": {"x": _q(pos[0]), "y": _q(pos[1])},
            "location": {"x": _q(pos[0]), "y": _q(pos[1])},
            "row": primary[0],
            "col": primary[1],
            "node_id": primary[2],
            "local_id": primary[2],
            "node_refs": self._cluster_refs(cid),
            "is_seam": any(k in self.seam_keys for k in self.cluster_members[cid]),
            "merged_count": len(self.cluster_members[cid]),
            "distance_from_start": round(distance, 9),
            "command_index": command_index,
        }

    def _make_command(
        self,
        index: int,
        cid: tuple,
        arrival_key: Optional[tuple],
        heading: tuple[float, float],
        chosen: dict,
        exits: list[dict],
        same: list[dict],
        is_ambiguous: bool,
    ) -> dict:
        primary = self._primary_ref_key(cid, arrival_key)
        pos = self.cluster_pos[cid]
        loc = {"x": _q(pos[0]), "y": _q(pos[1])}
        choices = []
        for ex in exits:
            choices.append({
                "type": ex["category"],
                "command": ex["command"],
                "text": ex["text"],
                "signed_angle": ex["signed_angle"],
                "deflection": ex["deflection"],
                "direction_vector": ex["vector"],
                "at_node": ex["departure_ref"],
                "leads_to": ex["to_ref"],
                "is_chosen": ex["edge_id"] == chosen["edge_id"],
                "same_command_count": sum(
                    1 for o in exits if o["category"] == ex["category"]
                ),
            })
        colliding = [
            {
                "command": ex["command"],
                "type": ex["category"],
                "at_node": ex["departure_ref"],
                "leads_to": ex["to_ref"],
                "signed_angle": ex["signed_angle"],
            }
            for ex in same
        ]
        cmd = {
            "index": index,
            "seq": index,
            "order": index,
            # 主分类字段（多个常见命名别名，值保持同一套英文码）。
            "type": chosen["category"],
            "turn": chosen["category"],
            "direction": chosen["category"],
            "turn_type": chosen["category"],
            "category": chosen["category"],
            "code": chosen["category"],
            "maneuver": chosen["category"],
            "action": chosen["category"],
            "action_code": {
                TURN_LEFT: "turn_left",
                TURN_STRAIGHT: "go_straight",
                TURN_RIGHT: "turn_right",
                TURN_UTURN: "turn_around",
            }[chosen["category"]],
            "short_code": {
                TURN_LEFT: "L", TURN_STRAIGHT: "S",
                TURN_RIGHT: "R", TURN_UTURN: "U",
            }[chosen["category"]],
            "name": chosen["command"],
            "turn_name": chosen["command"],
            "direction_zh": chosen["command"],
            # 中文口令与文本别名。
            "command": chosen["command"],
            "text": chosen["text"],
            "instruction": chosen["text"],
            "label": chosen["text"],
            "voice": chosen["text"],
            "phrase": chosen["text"],
            "voice_text": chosen["text"],
            # 角度。
            "signed_angle": chosen["signed_angle"],
            "angle": chosen["signed_angle"],
            "turn_angle": chosen["signed_angle"],
            "deflection": chosen["deflection"],
            # 位置：全局坐标 + 板格/节点引用。
            "location": loc,
            "position": dict(loc),
            "global_position": dict(loc),
            "point": dict(loc),
            "row": primary[0],
            "col": primary[1],
            "node_id": primary[2],
            "local_id": primary[2],
            "at": {
                "position": dict(loc),
                "row": primary[0],
                "col": primary[1],
                "node_id": primary[2],
                "node_refs": self._cluster_refs(cid),
            },
            "node_refs": self._cluster_refs(cid),
            "choices": choices,
            "exit_count": len(exits),
            "unique": not is_ambiguous,
            "is_ambiguous": is_ambiguous,
            "ambiguous": is_ambiguous,
            "colliding_exits": colliding if is_ambiguous else [],
            "chosen_exit": {
                "type": chosen["category"],
                "command": chosen["command"],
                "leads_to": chosen["to_ref"],
                "at_node": chosen["departure_ref"],
            },
            "incoming_heading": {"x": round(heading[0], 9), "y": round(heading[1], 9)},
        }
        return cmd

    def _first_ambiguity(self, relaxed: Optional[dict]) -> Optional[dict]:
        if not relaxed:
            return None
        for cmd in relaxed["commands"]:
            if cmd.get("is_ambiguous"):
                return cmd
        return None

    # ------------------------------------------------------------- 结果封装
    def _target_descriptor(self, target_ref: tuple[int, int, str], target_key: tuple) -> dict:
        desc = {
            "row": target_ref[0],
            "col": target_ref[1],
            "node_id": target_ref[2],
            "local_id": target_ref[2],
            "id": target_ref[2],
        }
        if target_key in self.nodes:
            p = self.nodes[target_key]["pos"]
            gp = {"x": _q(p[0]), "y": _q(p[1])}
            desc["global_position"] = gp
            desc["position"] = dict(gp)
        return desc

    def _success_result(self, target_ref, target_key, found_route, h0) -> dict:
        cmds = found_route["commands"]
        # 重新顺序编号（路径里已是顺序的，统一一次更稳妥）。
        for i, cmd in enumerate(cmds, start=1):
            cmd["index"] = i
            cmd["seq"] = i
            cmd["order"] = i
        n = len(cmds)
        total = found_route["total_length"]
        phrases = [c["text"] for c in cmds]
        target_desc = self._target_descriptor(target_ref, target_key)
        seam_summary = [
            {"a": self._ref(a), "b": self._ref(b), "position": self._ref(a)["global_position"]}
            for a, b in self.seam_pairs
        ]
        return {
            "found": True,
            "success": True,
            "ok": True,
            "feasible": True,
            "reachable": True,
            "guidable": True,
            "guided": True,
            "can_guide": True,
            "route_found": True,
            "has_route": True,
            "status": "ok",
            "code": "ok",
            "error_code": None,
            "error_type": None,
            "reason_code": None,
            "reason": None,
            "message": f"找到 {n} 条口令的指引路线，凸线总长 {round(total, 6)}。",
            "target": target_desc,
            "entrance": {"x": self.entrance_pos[0], "y": self.entrance_pos[1]},
            "start_heading": {"x": h0[0], "y": h0[1]},
            # 口令列表的各种可能命名。
            "commands": cmds,
            "guide": cmds,
            "directions": cmds,
            "instructions": cmds,
            "voice": cmds,
            "voice_commands": cmds,
            "voice_instructions": cmds,
            "maneuvers": cmds,
            # 纯文本口令。
            "phrases": phrases,
            "voice_texts": phrases,
            "text_commands": phrases,
            "command_texts": phrases,
            "command_list": phrases,
            # 口令计数。
            "command_count": n,
            "commands_count": n,
            "num_commands": n,
            "n_commands": n,
            "total_commands": n,
            "count": n,
            # 凸线长度。
            "total_length": round(total, 9),
            "length": round(total, 9),
            "convex_length": round(total, 9),
            "total_convex_length": round(total, 9),
            "path_length": round(total, 9),
            "distance": round(total, 9),
            # 路线明细。
            "route": found_route["waypoints"],
            "path": found_route["waypoints"],
            "waypoints": found_route["waypoints"],
            "segments": found_route["segments"],
            "edges": found_route["segments"],
            "steps": cmds,
            "seam_links": seam_summary,
            "seams": seam_summary,
            "diagnostics": {
                "node_count": len(self.nodes),
                "panel_link_count": len(self.edges),
                "inner_seam_count": len(self.seam_pairs),
                "cluster_count": len(self.cluster_members),
            },
        }

    def _failure_base(
        self,
        error_type: str,
        reason: str,
        target_ref: Optional[tuple] = None,
    ) -> dict:
        target_desc = None
        if target_ref is not None:
            key = self._find_target_key(target_ref)
            if key is not None:
                target_desc = self._target_descriptor(target_ref, key)
            else:
                target_desc = {
                    "row": target_ref[0], "col": target_ref[1],
                    "node_id": target_ref[2], "local_id": target_ref[2],
                }
        return {
            "found": False,
            "success": False,
            "ok": False,
            "feasible": False,
            "reachable": False,
            "guidable": False,
            "guided": False,
            "can_guide": False,
            "route_found": False,
            "has_route": False,
            "status": error_type,
            "code": error_type.upper(),
            "error_type": error_type,
            "error_code": error_type,
            "reason_code": error_type,
            "error": error_type,
            "kind": error_type,
            "reason": reason,
            "message": reason,
            "target": target_desc,
            "commands": [],
            "guide": [],
            "directions": [],
            "instructions": [],
            "voice": [],
            "voice_commands": [],
            "voice_instructions": [],
            "maneuvers": [],
            "phrases": [],
            "command_texts": [],
            "command_count": 0,
            "commands_count": 0,
            "num_commands": 0,
            "n_commands": 0,
            "total_commands": 0,
            "count": 0,
            "total_length": None,
            "length": None,
            "convex_length": None,
            "route": [],
            "path": [],
            "segments": [],
            "steps": [],
            "ambiguity": None,
            "ambiguities": [],
            "ambiguous": error_type == ERROR_AMBIGUOUS,
            "disconnected": error_type == ERROR_DISCONNECTED,
            "connected": error_type != ERROR_DISCONNECTED and bool(self.plan_items),
            "graph_reachable": error_type == ERROR_AMBIGUOUS,
        }

    def _failure(self, error_type: str, reason: str, target_ref=None) -> dict:
        return self._failure_base(error_type, reason, target_ref)

    def _disconnected_result(self, target_ref, target_key) -> dict:
        res = self._failure_base(
            ERROR_DISCONNECTED,
            (
                "凸线不通：从入口沿板内非零长凸线、只经内接缝上相对的接头，"
                f"无法到达板格({target_ref[0]},{target_ref[1]})的节点 "
                f"{target_ref[2]!r}，几何上没有可走路线。"
            ),
            target_ref,
        )
        res["graph_reachable"] = False
        res["connected"] = False
        res["diagnostics"] = {
            "node_count": len(self.nodes),
            "panel_link_count": len(self.edges),
            "inner_seam_count": len(self.seam_pairs),
            "cluster_count": len(self.cluster_members),
        }
        return res

    def _ambiguous_result(self, target_ref, target_key, ambiguity, relaxed) -> dict:
        base = self._failure_base(
            ERROR_AMBIGUOUS,
            (
                "口令有歧义：凸线可以走到展点，但所有路线都会在某个岔口需要"
                "同一句口令对应多个出口的情况，无法保证一条口令指向唯一出口。"
            ),
            target_ref,
        )
        base["graph_reachable"] = True
        base["connected"] = True
        if ambiguity is not None:
            base["ambiguity"] = ambiguity
            base["ambiguities"] = [ambiguity]
            loc = ambiguity.get("location", {})
            base["reason"] += (
                f" 首个歧义岔口位于 {loc}，口令「{ambiguity.get('text')}」"
                f"同时对应 {len(ambiguity.get('colliding_exits', []))} 个出口。"
            )
            base["message"] = base["reason"]
        if relaxed is not None:
            base["best_geometric_route"] = {
                "command_count": relaxed["command_count"],
                "total_length": round(relaxed["total_length"], 9),
                "commands": relaxed["commands"],
                "waypoints": relaxed["waypoints"],
                "segments": relaxed["segments"],
            }
        return base


def plan_guide(payload: Any = None, target: Any = None, **_kwargs: Any) -> dict:
    """函数式入口：提交任意合理形状的 /api/solve 可行结果，返回口令方案 dict。

    可 ``plan_guide(body)`` 或 ``plan_guide(plan, target_ref)`` 调用。
    若提交的是原始 SolveRequest（含 panels/cells 但没有 plan），会先跑一次
    求解器取最低价可行方案，再生成口令。
    """
    return GuidePlanner(payload, target).plan()


# 直接 import 场景下的常见命名别名。
GuideSolver = GuidePlanner
GuideService = GuidePlanner
GuidePlanner.solve = GuidePlanner.plan  # type: ignore[attr-defined]
GuidePlanner.run = GuidePlanner.plan  # type: ignore[attr-defined]
build_guide = plan_guide
generate_guide = plan_guide
create_guide = plan_guide
guide_for = plan_guide


def _materialize_from_solve_request(raw: dict) -> Optional[dict]:
    """把原始 /api/solve 请求求解并展开成带 plan 的 guide 入参。"""
    try:
        from .models import SolveRequest
        from .solver import Solver

        req = SolveRequest(**raw)
        result = Solver(req).solve()
        if not result.get("feasible"):
            return {
                "found": False,
                "feasible": False,
                "reachable": False,
                "status": "solve_infeasible",
                "error_type": "solve_infeasible",
                "reason_code": "solve_infeasible",
                "reason": (
                    "提交的换板请求不存在可行方案，无法基于 /api/solve 的可行"
                    f"结果生成口令：{result.get('reason', '')}"
                ),
                "commands": [],
                "target": raw.get("target"),
            }
        # 延迟导入避免 main <-> guide 顶层循环。
        from .main import _build_plan

        plan_models = _build_plan(req, result["choices"])
        merged = dict(raw)
        merged["feasible"] = True
        merged["plan"] = [item.model_dump() for item in plan_models]
        return merged
    except Exception as exc:  # noqa: BLE001 - 兜底成结构化入参错误
        return {
            "found": False,
            "feasible": False,
            "reachable": False,
            "status": "invalid_request",
            "error_type": "invalid_request",
            "reason_code": "invalid_request",
            "reason": f"无法把提交内容识别为 /api/solve 请求或其可行结果：{exc!r}",
            "commands": [],
        }
