"""Map admin Bearer authentication to the FastAPI response contract.
将管理员 Bearer 鉴权映射为 FastAPI 响应契约。
"""

from fastapi import HTTPException

from .auth import bearer_matches


def verify_admin_bearer(authorization: str | None, expected: str, *, detail: str) -> None:
    """Raise HTTP 401 with the caller's error detail and a Bearer challenge.
    鉴权失败时返回 HTTP 401、调用方的错误详情及 Bearer 质询。
    """
    if not bearer_matches(authorization, expected):
        raise HTTPException(
            status_code=401,
            detail=detail,
            headers={'WWW-Authenticate': 'Bearer'},
        )
