"""Thread-safe JSONL history for archived inspection captures.
已归档巡检抓拍的线程安全 JSONL 历史存储。
"""

from __future__ import annotations

import json
import os
import sys
import threading
from collections import deque
from copy import deepcopy
from itertools import islice
from pathlib import Path


class CaptureHistory:
    """Append-only JSONL store with a bounded in-memory recent window.
    带有限内存近期窗口的只追加 JSONL 存储。
    """

    def __init__(self, path: str | Path, max_memory: int = 500):
        self.path = Path(path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._items: deque[dict] = deque(maxlen=max(1, min(int(max_memory), sys.maxsize)))
        self._lock = threading.Lock()
        self._load()

    def _load(self) -> None:
        """Load existing records while tolerating truncated or corrupt lines.
        加载已有记录，同时容忍截断或损坏的行。
        """
        if not self.path.is_file():
            return
        with self.path.open(encoding='utf-8', errors='surrogateescape') as stream:
            for line in stream:
                try:
                    # Let universal newlines split legacy files while rejecting invalid UTF-8 per line.
                    # 保留旧文件的通用换行支持，逐行跳过无效 UTF-8。
                    line.encode('utf-8')
                    item = json.loads(line)
                except (UnicodeEncodeError, json.JSONDecodeError):
                    continue
                if isinstance(item, dict):
                    self._items.append(item)

    def append(self, record) -> dict:
        """Persist one record and return its dictionary form.
        持久化一条记录并返回其字典形式。
        """
        item = record if isinstance(record, dict) else record.model_dump()
        payload = json.dumps(item, ensure_ascii=False)
        stored = json.loads(payload)
        with self._lock:
            with self.path.open('a+b') as stream:
                # Keep an interrupted or unterminated line separate from this record.
                # 将中断或缺少换行符的旧记录与新记录分开。
                if stream.tell():
                    stream.seek(-1, os.SEEK_END)
                    separator = b'\n' if stream.read(1) != b'\n' else b''
                else:
                    separator = b''
                stream.write(separator + payload.encode('utf-8') + b'\n')
            self._items.append(stored)
        return item

    def recent(self, limit: int = 20) -> list[dict]:
        """Return the newest records in reverse chronological order.
        按时间倒序返回最新记录。
        """
        count = max(0, int(limit))
        with self._lock:
            return [deepcopy(item) for item in islice(reversed(self._items), min(count, len(self._items)))]

    def get(self, capture_id: str) -> dict | None:
        """Return one record by identifier, or None when absent.
        按标识返回一条记录，不存在时返回 None。
        """
        with self._lock:
            for item in reversed(self._items):
                if item.get('capture_id') == capture_id:
                    return deepcopy(item)
        return None

    def count(self) -> int:
        """Return the number of in-memory records.
        返回内存中的记录数量。
        """
        with self._lock:
            return len(self._items)
