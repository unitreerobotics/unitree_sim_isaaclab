# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Error model shared by the HTTP API, MCP and the Python SDK (same codes as sim_api/server.py)."""

from __future__ import annotations

CODES = ("INVALID_ARGUMENT", "NOT_FOUND", "UNSUPPORTED_CAPABILITY", "INVALID_SIM_STATE", "CONTROL_CONFLICT",
         "TIMEOUT", "BACKEND_ERROR", "PERMISSION_DENIED", "RESOURCE_EXHAUSTED")


class ApiError(Exception):
    def __init__(self, code: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.code = code if code in CODES else "BACKEND_ERROR"
        self.details = details  # structured data for the caller (e.g. {"port_conflict": [...]})


def classify(e: BaseException) -> tuple:
    """(code, message, http status) of an exception."""
    if isinstance(e, ApiError):
        code = e.code
    elif isinstance(e, PermissionError):
        code = "PERMISSION_DENIED"
    elif isinstance(e, TimeoutError):
        code = "TIMEOUT"
    elif isinstance(e, (KeyError, FileNotFoundError)):
        code = "NOT_FOUND"
    elif isinstance(e, ValueError):
        code = "INVALID_ARGUMENT"
    elif isinstance(e, RuntimeError):
        code = "INVALID_SIM_STATE"
    else:
        code = "BACKEND_ERROR"
    msg = e.args[0] if isinstance(e, KeyError) and e.args else str(e)
    status = {"INVALID_ARGUMENT": 400, "NOT_FOUND": 404, "PERMISSION_DENIED": 403, "TIMEOUT": 504,
              "CONTROL_CONFLICT": 409, "INVALID_SIM_STATE": 409, "UNSUPPORTED_CAPABILITY": 400,
              "RESOURCE_EXHAUSTED": 429}.get(code, 500)
    return code, str(msg), status
