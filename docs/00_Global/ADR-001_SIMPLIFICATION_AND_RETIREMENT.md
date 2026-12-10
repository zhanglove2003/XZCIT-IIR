# ADR-001：简化与退役（SIMPLIFICATION AND RETIREMENT）

- 状态：Accepted（已采纳）
- 日期：2026-11-30
- 适用范围：`XZCIT_IIR/inspection-robot` 全仓库
- 相关：`docs/00_Global/REFACTOR_PROGRESS.md`

## 背景（Context）

仓库在迭代中累积了多套并存实现：遗留 Python Web（`Master/Web/opi_robot/` 与 `opi_robot/web_node/`）、旧 `c50c-*` systemd 部署单元、单目视觉导航避障实验（`iir_navigation_vision`、`output/wp4-depth-static-*`），以及为兼容不同阶段产生的多语言胶水层与重复脚本/文档。并存实现带来维护成本、误用风险与 CI 噪音（存量测试基线曾达 121 条豁免）。为长期可维护，需要一次性确立去留原则。

## 决策（Decision）

### 决策 1：彻底退役遗留代码，不保留“防误用”旧副本

- 不再保留 `Master/Web/opi_robot/`、`opi_robot/web_node/`、旧 `c50c-*` systemd 单元等遗留实现；不设“只读副本/防误用副本”。
- 依据单一事实源原则：旧副本会持续制造双维护与误用风险，Git 历史已足以追溯。
- 由 Wave 1 执行清理。

### 决策 2：摄像头仅用于实时视频监控与纯抓拍，正式取消单目视觉导航避障

- 取消 `iir_navigation_vision` 单目视觉导航避障与 `output/wp4-depth-static-*` 深度探针路线。
- 摄像头职责收敛为：实时视频监控 + 纯抓拍。
- 由 Wave 2 执行移除。

### 决策 3：单一语言极简原则

- 同一功能若能用一种语言写好，就不拆多语言胶水层；避免为迁移/兼容长期保留跨语言桥接。
- 新增/变更功能优先在既有主语言内实现，减少语言边界与集成面。
- 由 Wave 3 落地。

## 后果（Consequences）

**正面**

- 维护面与误用面显著收敛，CI 噪音下降（Wave 0 已把测试基线清零）。
- 架构更易理解，新成员上手成本降低。

**负面 / 权衡**

- 移除单目导航意味着放弃该路线，如未来需要须重新立项。
- 退役与语言收敛需分波次推进，短期存在过渡期文档需同步更新。

## 约束与红线（Constraints / Non-negotiables）

- 严禁修改 STM32 电机方向/编码器极性；严禁重新生成 `C50C_HAL.ioc`。
- 全仓严格 UTF-8（无 BOM）+ LF；新增/修改代码注释采用“先英文，后中文”。
- Wave 0 仅聚焦测试卫生、0 引用脚本清理与基线清零，不动生产功能代码与 `deploy/systemd/`（留待 Wave 1）。

## 关联（Links）

- 进度与各波次验收标准：`docs/00_Global/REFACTOR_PROGRESS.md`