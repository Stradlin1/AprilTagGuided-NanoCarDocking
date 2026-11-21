#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AprilTag `/status` HTTP 客户端。

后台线程轮询 `GET /status`，解析每个 tag 的 id、中心像素、四角点（原始分辨率）。
PnP 位姿解算依赖 `corners_px`（4 个角点），若服务端未返回会标记 schema 不完整。

服务端要求：`camera_preview/apriltag_web_optimized.py` 需在 `annotate_preview()` 的
details 里增加 `"corners_px": [[x,y], ...]`（见 ros_dev/DESIGN.md §7）。
"""

from __future__ import annotations

import json
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple


@dataclass
class TagObservation:
    tag_id: int
    center_px: Tuple[float, float]
    corners_px: Optional[List[Tuple[float, float]]]  # 4 角点，原始分辨率
    dx_px: float = 0.0
    dy_px: float = 0.0


@dataclass
class Snapshot:
    tags: Dict[int, TagObservation]
    received_at: float
    problem: str
    seq: Optional[int] = None
    has_corners: bool = False


def _fnum(value: Any) -> Optional[float]:
    try:
        x = float(value)
        return x if x == x and x not in (float("inf"), float("-inf")) else None
    except (ValueError, TypeError):
        return None


def _corners(value: Any) -> Optional[List[Tuple[float, float]]]:
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        return None
    out = []
    for item in value:
        if not isinstance(item, (list, tuple)) or len(item) < 2:
            return None
        x, y = _fnum(item[0]), _fnum(item[1])
        if x is None or y is None:
            return None
        out.append((x, y))
    return out


def parse_status(payload: Dict[str, Any], width: float) -> Tuple[Dict[int, TagObservation], bool]:
    """返回 (tags_by_id, has_corners)。所有角点均视为原始分辨率像素。"""
    tags: Dict[int, TagObservation] = {}
    has_corners = False
    raw_tags = payload.get("tags")
    if not isinstance(raw_tags, list):
        return tags, False
    for item in raw_tags:
        if not isinstance(item, dict):
            continue
        tid = item.get("id")
        if tid is None:
            continue
        tid = int(tid)
        center = item.get("center_px", item.get("center", item.get("centre")))
        if isinstance(center, (list, tuple)) and len(center) >= 2:
            cx, cy = _fnum(center[0]), _fnum(center[1])
        else:
            cx = _fnum(item.get("cx", item.get("center_x")))
            cy = _fnum(item.get("cy", item.get("center_y")))
        if cx is None or cy is None:
            # 无中心但可能有角点：用角点均值
            corners = _corners(item.get("corners_px"))
            if corners is None:
                continue
            xs = [p[0] for p in corners]
            ys = [p[1] for p in corners]
            cx, cy = sum(xs) / 4.0, sum(ys) / 4.0
        else:
            corners = _corners(item.get("corners_px"))
        obs = TagObservation(
            tag_id=tid,
            center_px=(cx, cy),
            corners_px=corners,
            dx_px=_fnum(item.get("dx_px", item.get("dx"))) or 0.0,
            dy_px=_fnum(item.get("dy_px", item.get("dy"))) or 0.0,
        )
        if corners is not None:
            has_corners = True
        tags[tid] = obs
    return tags, has_corners


class AprilTagClient:
    """后台轮询 AprilTag /status。"""

    def __init__(self, url: str, width: float, height: float,
                 period: float, timeout: float, logger=None):
        self.url = url
        self.width = width
        self.height = height
        self.period = period
        self.timeout = timeout
        self.log = logger if logger is not None else print
        self._lock = threading.Lock()
        self._snapshot = Snapshot({}, 0.0, "not connected", None, False)
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._work, name="apriltag-status", daemon=True)

    def start(self) -> None:
        self._worker.start()

    def stop(self) -> None:
        self._stop.set()
        self._worker.join(timeout=0.6)

    def snapshot(self) -> Snapshot:
        with self._lock:
            return self._snapshot

    def _work(self) -> None:
        while not self._stop.is_set():
            start = time.monotonic()
            try:
                req = urllib.request.Request(self.url, headers={
                    "Accept": "application/json", "Cache-Control": "no-cache"})
                with urllib.request.urlopen(req, timeout=self.timeout) as r:
                    payload = json.loads(r.read(512000).decode("utf-8"))
                if not isinstance(payload, dict):
                    raise ValueError("/status 必须返回 JSON 对象")
                image_size = (int(payload.get("width", -1)), int(payload.get("height", -1)))
                expected_size = (int(self.width), int(self.height))
                if image_size != expected_size:
                    raise ValueError("相机尺寸 %s 与标定尺寸 %s 不符" % (image_size, expected_size))
                seq = payload.get("seq")
                if type(seq) is not int or seq < 0:
                    raise ValueError("/status 缺少有效的逐帧 seq")
                if not isinstance(payload.get("tags"), list):
                    raise ValueError("/status 缺少 tags 列表")
                tags, has_corners = parse_status(payload, self.width)
                with self._lock:
                    self._snapshot = Snapshot(
                        tags=tags, received_at=time.monotonic(), problem="",
                        seq=seq, has_corners=has_corners,
                    )
            except (OSError, ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                with self._lock:
                    self._snapshot = Snapshot(
                        tags={}, received_at=time.monotonic(),
                        problem="status request failed: %s" % exc,
                        seq=None, has_corners=False,
                    )
            self._stop.wait(max(0.0, self.period - (time.monotonic() - start)))
