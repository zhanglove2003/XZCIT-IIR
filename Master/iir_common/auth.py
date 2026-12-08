"""Shared admin Bearer-token authentication helpers.
共享的管理员 Bearer 令牌鉴权辅助。

Both the Gateway and the OTA agent previously carried their own byte-identical
``authorize`` logic (Bearer prefix + ``secrets.compare_digest`` + fail-closed
401). This module is the single source for that behaviour; it depends only on
the standard library and ``fastapi.HTTPException`` and never imports a service
module.
Gateway 与 OTA 代理此前各自携带一份逐字相同的 ``authorize`` 逻辑（Bearer 前缀 +
``secrets.compare_digest`` + 未配置即失败关闭 401）。本模块是该行为的唯一真源，
仅依赖标准库与 ``fastapi.HTTPException``，且从不导入任何服务模块。
"""

from __future__ import annotations

import os
import secrets

from fastapi import HTTPException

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


def verify_admin_bearer(authorization: str | None, expected: str, *, detail: str) -> None:
    """Raise HTTP 401 unless the request carries a valid admin Bearer token.

    ``detail`` is provided by the caller so each service keeps its exact 401
    payload (``ADMIN_AUTH_REQUIRED`` vs ``OTA_ADMIN_AUTH_REQUIRED``) and the
    ``WWW-Authenticate: Bearer`` challenge. The token value is never logged.
    除非请求携带有效管理员 Bearer 令牌，否则抛 HTTP 401。``detail`` 由调用方提供，
    以保留各服务原有的 401 文案（``ADMIN_AUTH_REQUIRED`` / ``OTA_ADMIN_AUTH_REQUIRED``）
    与 ``WWW-Authenticate: Bearer`` 质询；令牌值不落日志。
    """
    if not bearer_matches(authorization, expected):
        raise HTTPException(
            status_code=401,
            detail=detail,
            headers={'WWW-Authenticate': 'Bearer'},
        )
