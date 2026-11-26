# 触摸导览图换板试算 + 指路口令服务

馆内触摸导览图部分板磨损，需要在满足物理拼接与导览连通要求的前提下，
求**更换费最低**的逐格用板方案。本服务用 FastAPI 实现，容器化启动，
并在 `/docs` 提供可直接试算的交互文档和样例。

在 `/api/solve` 得到 `feasible=true` 的方案后，还可以把**整个可行响应**
提交给新增的 **`POST /api/guide` 指路口令接口**，按「板格 `row/col` +
节点编号 `node_id`」指定展点，生成口令条数最少、同数时凸线总长最短的
录音走法。

## 业务规则

1. 图面最多 **3 行 4 列**（共 12 格），逐格录入。
2. 每格最多 **2 种带报价备板**；非必换格还可以**免费留用旧板**，
   必换位置只能选备板。
3. 每块板用格内局部坐标 `[0,1] × [0,1]` 描述：
   - **凸线接头**（`is_connector=true`）必须在板边缘（x 或 y 为 0/1）；
   - 板内**连线**连接同板两个节点；
   - **展点**是标记为 `point_ids` 的节点。
4. 拼接约束（求解器强制保证）：
   - 接缝两侧的接头**逐一对齐**：同一接缝位置两侧都有、或都没有；
   - 图外缘除**指定入口**外不允许出现任何接头；
   - 从入口沿凸线（板内连线 + 接缝接头贯通）必须能走到**每个必达展点**。
5. 找到可行方案时返回逐格用板（备板/旧板、各自费用）与总价；
   找不到时 `feasible=false` 并给出首要失败原因。

坐标换算：第 `r` 行第 `c` 列格内局部坐标 `(x,y)` 对应
图面全局坐标 `(c+x, r+y)`，响应里的节点坐标均为图面坐标。

## 启动（Docker Compose）

```bash
docker compose up --build
```

- 交互文档：<http://localhost:8000/docs>
- 健康检查：<http://localhost:8000/health>
- 试算接口：`POST /api/solve`
- 指路口令：`POST /api/guide`

在 `/docs` 展开 `POST /api/solve`，点 **Try it out**，请求体右侧可直接
选择三个内置样例（可行最低价、接缝对齐但展点不可达、接缝错位），
点 **Execute** 即可看到结构化结果。

`POST /api/guide` 同样内置了五个可直接 **Try it out → Execute** 的样例：

| 样例 | 内容 |
| --- | --- |
| `junction_from_north` | **从北侧进入同一十字岔口**，走东侧出口 → `左转` |
| `junction_from_west` | **从西侧进入同一个岔口**，仍走东侧出口 → `直行` |
| `seam_pool_ambiguous` | 提交内置 `feasible_min_cost` 结果并指向 BR 展点 `n3`，接缝两侧出口合并后「左转」对应两个出口 → 口令有歧义 |
| `ambiguous` | 两条出口落在同一转向区间，口令无法唯一指向 → `ambiguous` |
| `disconnected` | 目标节点未接凸线 → `disconnected`（凸线不通） |

前两个样例是同一块 `JPLUS` 岔口板、同一个 `j=(1.5,1.5)` 节点，仅进入方向
不同，可对照「同一岔口、不同方向」时口令如何变化。

## 本地开发（无 Docker 时）

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
uvicorn app.main:app --reload
# 自测
pip install pytest httpx
pytest -q
```

## 请求示例

```json
{
  "rows": 1,
  "cols": 2,
  "entrance": { "x": 0.5, "y": 0 },
  "must_reach": [{ "x": 1.5, "y": 0.5 }],
  "panels": {
    "P-A": {
      "id": "P-A",
      "price": 100,
      "nodes": [
        { "id": "top", "position": {"x": 0.5, "y": 0}, "is_connector": true },
        { "id": "right", "position": {"x": 1, "y": 0.5}, "is_connector": true },
        { "id": "p", "position": {"x": 0.3, "y": 0.7}, "is_connector": false }
      ],
      "links": [{"a": "top", "b": "right"}, {"a": "right", "b": "p"}],
      "point_ids": ["p"]
    }
  },
  "cells": [
    {"row": 0, "col": 0, "must_replace": true, "candidates": ["P-A"]},
    {"row": 0, "col": 1, "must_replace": true, "candidates": []}
  ]
}
```

## 响应说明

| 字段 | 含义 |
| --- | --- |
| `feasible` | 是否存在可行方案 |
| `total_cost` | 可行时的最低更换总价（旧板免费，不计价） |
| `reason` | 不可行时的首要原因（接缝错位/外缘违规/展点缺失/不可达等） |
| `plan[].choice` | `spare`=付费备板，`old`=留用旧板（price=0） |
| `plan[].nodes[].global_position` | 节点的图面坐标，接头/展点均有标记 |
| `reachable_points` / `unreachable_points` | 必达展点的连通结果 |
| `diagnostics` | 求解过程统计（访问组合数、各类剪枝次数） |

## 指路口令接口 `POST /api/guide`

### 请求体

标准形状就是「`/api/solve` 的成功响应 + 一个 `target`」，可直接把
`/api/solve` 的 JSON 结果整体粘贴，再补 `target`：

```jsonc
{
  // ……/api/solve 成功响应的全部字段（feasible、entrance、plan 等）……
  "target": { "row": 1, "col": 2, "node_id": "p" }
}
```

- `target.row` / `target.col`：展点所在板格（从 0 起）。
- `target.node_id`：该板 `nodes[].id`（即响应 `plan[].nodes[].local_id`）。
- 为兼容不同调用方，运行时还接受：
  - 把 solve 结果包在 `solution` / `result` / `solve_result` / `response` /
    `data` 等字段里；
  - `target` 用 `point` / `exhibit` / `destination` 等命名，节点编号用
    `local_id` / `id` / `point_id`，板格可用 `cell_row` / `cell_col` 或
    `cell: [r, c]` / `cell: {row, col}`；
  - 直接提交原始 `/api/solve` 请求（含 `panels` + `cells`，无 `plan`），
    服务会先求最低价可行方案再生成口令；
  - 顶层直接给 `nodes` / `links` 的单图，或用目标全局坐标 `{x, y}` 兜底匹配。
- 另有同义路径 `/api/directions`、`/api/route`、`/api/commands`、
  `/api/navigation`、`/api/voice`、`/api/solve/guide` 等，便于对接。

### 指路规则（与需求逐条对应）

1. **板内凸线按非零长直线走**：每条 `link` 取两端全局坐标连成直线，
   凸线长度为欧氏距离；长度为 0 的连线没有方向，只把两个同址端点透明合并，
   不产生 `atan2(0,0)`。
2. **跨板只拼合内接缝上相对的接头**：按接头位于板的哪条边，找相邻格对侧边、
   同接缝坐标的那个接头配成零长接缝。**不会**因为两个节点全局坐标相同就
   合并——接缝同址的非接头节点（或角部、错位接头）仍然各自保留。
3. **起步方向**：由 `entrance` 所在外缘取垂直朝图内的法向
   （上缘 `(0,+1)`、下缘 `(0,-1)`、左缘 `(+1,0)`、右缘 `(-1,0)`，
   坐标 y 向下）。
4. **来路不计为出口；只剩一个出口就沿线走**，不产生口令（板内 90° 急弯
   但只有一条线时也不发口令，让访客顺凸线摸下去）。
5. **岔口合并接缝两侧全部出口**后，按当前前进方向归类：
   - 有符号偏角 `atan2(cross, dot)`，坐标 y 向下，故负值=左转、正值=右转；
   - `|偏角| ≤ 30°` → `straight`（**直行**，含 30°）；
   - `|偏角| ≈ 180°` → `uturn`（**掉头**）；
   - 其余负角 `left`（**左转**）、正角 `right`（**右转**）。
6. **一条口令必须指向唯一出口**：同一岔口若有两个出口落入同一转向类别，
   该类别口令有歧义、对应走法不可用；搜索会改走其它可唯一指引的路线
   （包括绕环从另一方向进入同一岔口）。
7. **优化目标为字典序**：先令口令条数最少，条数相同再令所经板内凸线
   总长度最短。用状态 `(岔口簇, 来路连线)` 的 Dijkstra 实现，因为歧义是否
   成立取决于从哪个方向进来。接缝长度为 0，不计入凸线总长。

### 响应（成功）

```jsonc
{
  "found": true,
  "status": "ok",
  "command_count": 1,
  "total_length": 2.5,          // 板内凸线总长，格宽为 1
  "start_heading": { "x": 0, "y": 1 },
  "commands": [
    {
      "index": 1,
      "type": "left",           // left | straight | right | uturn
      "command": "左转",         // 可直接录音的中文口令
      "location": { "x": 1.5, "y": 1.5 },
      "row": 1, "col": 1, "node_id": "j",
      "node_refs": [ /* 岔口簇涉及的板格节点；接缝岔口有两个引用 */ ],
      "signed_angle": -90.0, "deflection": 90.0,
      "exit_count": 3, "unique": true,
      "choices": [ /* 每个出口的类别/角度/通向节点，便于图面标注 */ ]
    }
  ],
  "route": [ /* 依次经过的岔口/节点与全局坐标、是否接缝 */ ],
  "segments": [ /* 每条板内凸线：所在板格/板号、起讫引用、长度 */ ]
}
```

为降低对接成本，响应同时带 `feasible/success/ok`、`directions/instructions/
guide`（同一份口令对象）、`phrases/command_texts`（纯中文口令数组）、
`length/convex_length`、`path/waypoints` 等别名；每条口令也有
`turn/direction/category/code/action` 与 `text/instruction/label/voice`
等别名字段。

### 响应（找不到路线）

两种失败都返回 HTTP 200 + 结构化体，用 `error_type` / `status` 区分：

- `"disconnected"`：**凸线不通**。只经板内非零长凸线与内接缝相对接头，
  入口与目标在几何上不连通。
- `"ambiguous"`：**口令有歧义**。几何上可达，但所有路线都必然在某个岔口
  遇到「同一句口令对应多个出口」。响应额外给出 `ambiguity`（首个歧义岔口的
  位置、口令、相撞出口列表）与 `best_geometric_route`（不带唯一性约束时的
  最优几何路线，供标注问题位置）。
- 另有 `"target_not_found"` / `"entrance_not_found"` / `"invalid_request"`
  / `"solve_infeasible"` 等输入类错误。

## 求解算法

每格至多 3 个选项（2 备板 + 1 旧板），12 格组合上限 3¹² ≈ 53 万，
采用按格深度优先回溯，并在回溯中增量剪枝：

1. **展点归属剪枝**：所选板在该格必达展点位置必须有对应展点节点；
2. **外缘剪枝**：外缘接头只能出现在指定入口；
3. **接缝对齐剪枝**：与上方、左方已拼格的接头逐一对齐（双向检查）；
4. **连通性增量维护**：可回滚并查集（DSU）合并板内连线与同坐标接缝接头，
   叶节点检查入口与全部必达展点是否同一连通分量；
5. **费用下界剪枝**：当前累计费用不低于已知最优解时立即剪枝，
   保证返回的是最低价方案。

实测最坏对抗场景（3×4、每格 2 候选、失败只能在叶节点暴露，约 2 千个
完整方案评估）耗时约 0.3 秒，满足交互式试算。

## 目录结构

```
app/            FastAPI 应用
  models.py     请求/响应模型与校验、/docs 示例装载
  solver.py     /api/solve 换板组合回溯求解器
  guide.py      /api/guide 指路口令规划（接缝拼合、转向归类、唯一性、Dijkstra）
  main.py       接口与 /docs 文档装配
tests/          pytest 自测（58 个用例：换板 23 + 指路 35）
examples/       /docs 内置试算样例（3 个 solve + 5 个 guide）
scripts/        生成 guide 内置样例的脚本（样例本身由 /api/solve 实算得到）
Dockerfile, docker-compose.yml, requirements.txt
```

> 重新生成 guide 样例：
> `PYTHONPATH=<python 依赖目录> python3 scripts/make_guide_examples.py`

## 已知边界

- 接头只支持边中位置，落在格角点（如 (1,1)）的接头会被显式拒绝；
- 板不支持旋转/翻转，朝向以录入坐标为准；
- 同一坐标位置每块板只允许一个接头节点。
