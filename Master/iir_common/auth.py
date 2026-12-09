"""Shared admin token configuration and matching.
共享的管理员令牌配置与校验。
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


def admin_token_matches(candidate: object, expected: str) -> bool:
    """Compare nonempty admin tokens as UTF-8 bytes, failing closed on invalid inputs.
    按 UTF-8 字节比较非空管理员令牌，输入无效时拒绝。
    """
    if not expected or not isinstance(candidate, str) or not candidate:
        return False
    try:
        return secrets.compare_digest(candidate.encode('utf-8'), expected.encode('utf-8'))
    except UnicodeEncodeError:
        return False


def bearer_matches(authorization: str | None, expected: str) -> bool:
    """Extract an HTTP Bearer credential and apply the shared token check.
    提取 HTTP Bearer 凭据并使用通用令牌校验。
    """
    if authorization is None or not authorization.startswith(_BEARER_PREFIX):
        return False
    return admin_token_matches(authorization[len(_BEARER_PREFIX):], expected)
