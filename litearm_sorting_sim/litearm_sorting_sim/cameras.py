#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""cameras.py — 实时显示双腕相机的 Tkinter 窗口。

本机 pip 版 OpenCV 没有编译 HighGUI/GTK，``cv2.imshow`` 会直接报
"The function is not implemented"。ROS 的 /usr/bin/python3 自带 tkinter，
这里用 Tkinter + PIL.ImageTk 显示两路腕相机 RGB，按固定周期刷新。
"""

from __future__ import annotations

from typing import Any

import numpy as np


class WristCameraWindows:
    """一个窗口内并排显示 left/right 腕相机画面。"""

    def __init__(self, sides: tuple[str, ...] = ("left", "right"), scale: float = 0.75):
        import tkinter as tk
        from PIL import ImageTk

        self._tk = tk
        self._ImageTk = ImageTk
        self._scale = float(scale)
        self._closed = False
        self._photos: dict[str, Any] = {}

        self.root = tk.Tk()
        self.root.title("LiteArm wrist cameras")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.bind("<Escape>", lambda _e: self._on_close())
        self.root.bind("q", lambda _e: self._on_close())

        outer = tk.Frame(self.root)
        outer.pack()
        self._labels: dict[str, Any] = {}
        self._titles: dict[str, Any] = {}
        for side in sides:
            sub = tk.Frame(outer)
            sub.pack(side=tk.LEFT, padx=4, pady=4)
            title = tk.Label(sub, text=f"wrist_{side}", font=("Sans", 12, "bold"))
            title.pack()
            label = tk.Label(sub)
            label.pack()
            self._labels[side] = label
            self._titles[side] = title

    @property
    def closed(self) -> bool:
        return self._closed

    def _on_close(self) -> None:
        self._closed = True
        try:
            self.root.destroy()
        except Exception:
            pass

    def update(self, views: dict[str, np.ndarray], sim_time: float) -> None:
        """把两路 RGB 帧显示到窗口；窗口已关闭时自动标记 closed。"""
        if self._closed:
            return
        from PIL import Image

        for side, rgb in views.items():
            img = Image.fromarray(rgb)
            if self._scale != 1.0:
                img = img.resize(
                    (max(1, int(img.width * self._scale)), max(1, int(img.height * self._scale)))
                )
            photo = self._ImageTk.PhotoImage(image=img)
            self._photos[side] = photo  # 保持引用，避免 Tk 图像被 GC
            label = self._labels.get(side)
            if label is not None:
                label.configure(image=photo)
            title = self._titles.get(side)
            if title is not None:
                title.configure(text=f"wrist_{side}  t={sim_time:6.1f}s")
        try:
            self.root.update()
        except Exception:
            self._closed = True

    def close(self) -> None:
        self._on_close()
