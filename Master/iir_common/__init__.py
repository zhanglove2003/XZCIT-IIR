"""Shared cross-service helpers for the IIR Master services (Gateway, OTA).
IIR Master 各服务（Gateway、OTA）之间共享的辅助模块。

This package is intentionally dependency-light and must not import any service
module, to keep it free of reverse coupling between Gateway and OTA.
本包刻意保持轻依赖，且不得导入任何服务模块，以避免 Gateway 与 OTA 之间的反向耦合。
"""