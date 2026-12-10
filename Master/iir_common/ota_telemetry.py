"""Freshness policy for the Gateway-to-OTA telemetry contract.
Gateway 到 OTA 遥测契约的时效规则。
"""


def is_fresh_age(age_seconds: float) -> bool:
    """Accept a sample aged zero to two seconds, inclusive.
    接受年龄在零至两秒之间的观测，包含边界。
    """
    return 0 <= age_seconds <= 2.0
