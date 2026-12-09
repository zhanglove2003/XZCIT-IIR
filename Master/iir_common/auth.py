"""Shared admin token configuration and Bearer matching.
共享的管理员令牌配置与 Bearer 校验。
"""

from __future__ import annotations

import os
import secrets

# Bearer scheme prefix including the single trailing space (RFC 6750).
# Bearer 方案前缀（含单个尾随空格，RFC 6750）。
_BEARER_PREFIX = 'Bearer '


def admin_token_from_env() -> str:
    """Return the configured admin token, preferring ``IIR_ADMIN_TOKEN``.

    Gateway, OTA and BLE share this lookup. Strip surrounding whitespace and
    fall back to the legacy ``IIR_OTA_ADMIN_TOKEN`` if the preferred value is empty.
    Gateway、OTA 和 BLE 共用此解析逻辑。去掉两端空白；首选值为空时回退
    到旧名 ``IIR_OTA_ADMIN_TOKEN``。
    """
    return (
        os.environ.get('IIR_ADMIN_TOKEN', '').strip()
        or os.environ.get('IIR_OTA_ADMIN_TOKEN', '').strip()
    )


def bearer_matches(authorization: str | None, expected: str) -> bool:
    """Constant-time check that ``Authorization`` is a matching Bearer token.

    Returns ``False`` (and therefore fails closed) when the expected token is
    empty, the header is missing, or the scheme prefix is absent.
    常量时间校验 ``Authorization`` 是否为匹配的 Bearer 令牌。当期望令牌为空、
    头缺失或缺少方案前缀时返回 ``False``（即失败关闭）。
    """
    if not expected or not authorization or not authorization.startswith(_BEARER_PREFIX):
        return False
    return secrets.compare_digest(
        authorization[len(_BEARER_PREFIX):].encode(),
        expected.encode(),
    )
