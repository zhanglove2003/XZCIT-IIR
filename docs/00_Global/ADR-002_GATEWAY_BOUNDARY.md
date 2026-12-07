# ADR-002：Gateway 边界与单语言演进评估

- **状态（Status）**：Proposed（供后续决策；本 ADR 不落地任何 Gateway 重写）
- **日期（Date）**：2026-12-01
- **关联（Related）**：ADR-001（架构降熵与单一语言极简原则）、Wave 4 边界收口

## 背景（Context）

`Master/Gateway`（Python，FastAPI，`:8089`）承担巡检业务网关职责：订阅 ROS 2 遥测、
驱动 `InspectionCapture` 抓拍链路、以只读方式给 OTA 代理提供 `/internal/ota/state`、
归档抓拍历史，并对外提供 `/api/inspection/*`、`/ws/inspection`、`/captures/*`、
`/media/*`。`Master/OTA`（Python，`:8090`）是独立 OTA 代理，是 OTA 状态的**唯一写入者**。

ADR-001 确立“单一语言极简、消除冗余胶水层”原则，因此需要客观评估：`Master/Gateway`
是继续保留为独立 Python 服务，还是后续并入 Rust `Master/Web-Next`（axum）。本 ADR 只做
评估与结论，不修改 Gateway 运行时代码。

## 候选方案（Options）

### 方案 A：保留 Python Gateway 作为独立服务（推荐）

- Gateway 继续以 Python/FastAPI 独立运行于 `:8089`，`iir-gateway.service` 独立托管。
- 仅在边界层面收口：确认 OTA 只读遥测职责、清理浅封装、统一管理员鉴权（本波已落地
  `Master/iir_common/auth.py`）。

### 方案 B：将 Gateway 并入 Rust `Web-Next`

- 用 axum 重写 Gateway 的巡检业务路由、抓拍链路与归档，统一为单一 Rust 服务。

## 实测耦合点（Decision Drivers）

- **ROS 2 `InspectionCapture` 服务调用**：Gateway 通过 rclpy 调用
  `iir_interfaces/srv/InspectionCapture` 完成抓拍，依赖 `rclpy` 与生成的接口包。
- **多路遥测订阅**：Gateway 订阅运动/电池/对接/巡逻/充电/版本/导航心跳等多类 ROS 话题
  （参见 `Master/Gateway/app/ota_state.py` 与 `telemetry` 读者）用于 OTA 互锁与状态快照。
- **归档实现为 JSONL + `/media`，非 SQLite**：抓拍历史由 `Master/Gateway/app/history.py`
  以 JSONL（`history.jsonl`）方式落盘，媒体存 `/media`；**不存在 SQLite 归档**（纠正
  早期规格假设）。
- **Web-Next 现状**：Rust axum 服务，零 `rclrs` 依赖，不含 rclpy 运行时；在 Web-Next 内
  复刻 rclpy 抓拍与多话题订阅需要引入 Rust ROS 2 绑定或跨进程桥接，成本高。

## 决策（Decision）

**倾向方案 A：保留 Python Gateway 作为独立服务，暂不并入 Rust Web-Next。**

理由：Gateway 的核心价值（rclpy 抓拍服务调用 + 多话题遥测订阅 + JSONL/媒体归档）深度
绑定 Python ROS 2 运行时；并入 Rust 需引入 ROS 2 Rust 绑定或额外桥接，**改动面大、风险高、
收益低**，违背“以总复杂度最低方式收敛”的极简取向。当前仅需在边界与鉴权层面收口即可
（Wave 4 Commit 1 已完成）。

## 后果（Consequences）

**正面**
- 保持现有 `/api/inspection/*`、`/ws/inspection`、`/captures/*`、`/media/*`、`/internal/ota/state`
  契约零变更，无回归风险。
- 维持 `iir-ota-agent.service` 独立、`iir-chassis.service` 无 `Wants=` 解耦的既有部署拓扑。

**负面 / 权衡**
- 保留双语言（Python Gateway + Rust Web-Next），未完全达成“单一语言”。
- 需长期维护两套管理员鉴权（已通过 `Master/iir_common/auth.py` 归一到单一实现降低重复）。

**后续演进触发条件**
- 若未来 Rust 侧获得成熟的 ROS 2 绑定并完成 `InspectionCapture` 等价实现，可重新评估并
  升格为方案 B；届时以独立 ADR 替代本 ADR。

## 约束继承（Constraints）

- 继承 ADR-001：不破坏对外路由/JSON 契约；不做无收益的大规模语言迁移。
- 本 ADR 不修改 Gateway 源码与运行时；Gateway 仍为 OTA 只读遥测方，`Master/OTA` 仍为
  OTA 状态唯一写入者。