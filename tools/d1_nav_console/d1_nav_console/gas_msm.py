"""解析 Agent 上 MSM-TPCVF 脚本输出的 GAS_JSON。"""
from __future__ import annotations

import json
import re

_GAS_JSON = re.compile(r"GAS_JSON=(\{.*\})")


def parse_gas_output(text: str) -> dict:
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("GAS_JSON="):
            raw = line.split("=", 1)[1]
            try:
                return json.loads(raw)
            except json.JSONDecodeError:
                m = _GAS_JSON.search(text)
                if m:
                    return json.loads(m.group(1))
    m = _GAS_JSON.search(text)
    if m:
        return json.loads(m.group(1))
    tail = text.strip()[-800:]
    return {"ok": False, "error": "no GAS_JSON in output", "raw_tail": tail}