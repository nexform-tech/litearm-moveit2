#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""mujoco_mesh_cache.py — 把 URDF 里的 package:// 网格转成 MuJoCo 可加载的 OBJ。

MuJoCo 的 STL 解码器单个网格最多 200000 个三角面；LiteArm 的部分 link STL
超过这个上限（例如 joint5 约 204916 面），直接加载会失败。这里把二进制 STL
转成 OBJ，并按 文件路径+mtime+size 做内容缓存，避免每次启动重复转换。

大网格只需转换一次；缓存目录默认
``${XDG_CACHE_HOME:-~/.cache}/litearm_dual_arm/mjcf_meshes``。
"""

from __future__ import annotations

import hashlib
import os
import pathlib
import re
import struct
import tempfile

from ament_index_python.packages import get_package_share_directory


def default_cache_dir() -> pathlib.Path:
    base = os.environ.get("XDG_CACHE_HOME") or os.path.join(
        os.path.expanduser("~"), ".cache"
    )
    return pathlib.Path(base) / "litearm_dual_arm" / "mjcf_meshes"


def _cache_key(path: pathlib.Path) -> str:
    stat = path.stat()
    payload = f"{path.resolve()}:{stat.st_mtime_ns}:{stat.st_size}".encode()
    return hashlib.sha256(payload).hexdigest()[:16]


def stl_to_obj(stl_path: pathlib.Path, obj_path: pathlib.Path) -> None:
    """二进制 STL → OBJ；非二进制 STL 给出明确错误。"""
    data = stl_path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"STL too short: {stl_path}")
    triangle_count = struct.unpack("<I", data[80:84])[0]
    expected = 84 + triangle_count * 50
    if triangle_count == 0 or len(data) != expected:
        raise ValueError(
            f"only binary STL is supported: {stl_path} "
            f"(size={len(data)}, faces={triangle_count})"
        )

    obj_path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(
        prefix=obj_path.name + ".", suffix=".tmp", dir=str(obj_path.parent)
    )
    try:
        with os.fdopen(fd, "w", encoding="ascii") as stream:
            stream.write(f"# generated from {stl_path}\n")
            for index in range(triangle_count):
                offset = 84 + index * 50
                values = struct.unpack("<12f", data[offset : offset + 48])
                for vertex in (values[3:6], values[6:9], values[9:12]):
                    stream.write(
                        "v %.9g %.9g %.9g\n" % (vertex[0], vertex[1], vertex[2])
                    )
            for index in range(triangle_count):
                first = index * 3 + 1
                stream.write(f"f {first} {first + 1} {first + 2}\n")
        os.replace(tmp_name, obj_path)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def resolve_mesh_uri(uri: str, cache_dir: pathlib.Path | None = None) -> str:
    """把 package://pkg/rest 解析成绝对路径；STL 转成缓存 OBJ。"""
    if uri.startswith("package://"):
        package, rest = uri[len("package://") :].split("/", 1)
        path = pathlib.Path(get_package_share_directory(package)) / rest
    else:
        path = pathlib.Path(uri)
    if not path.is_absolute():
        raise ValueError(f"mesh path must be absolute or package://: {uri}")
    if not path.exists():
        raise FileNotFoundError(f"mesh does not exist: {path}")
    if path.suffix.lower() != ".stl":
        return str(path)

    target_dir = pathlib.Path(cache_dir) if cache_dir else default_cache_dir()
    obj_path = target_dir / f"{path.stem}_{_cache_key(path)}.obj"
    if not obj_path.exists():
        stl_to_obj(path, obj_path)
    return str(obj_path)


_PACKAGE_URI = re.compile(r'package://([^/]+)/([^"\s]+)')


def rewrite_urdf_meshes(xml_text: str, cache_dir: pathlib.Path | None = None) -> str:
    """把所有 package:// 网格替换成 MuJoCo 可读的绝对路径。"""
    cache = pathlib.Path(cache_dir) if cache_dir else default_cache_dir()
    return _PACKAGE_URI.sub(
        lambda match: resolve_mesh_uri(match.group(0), cache),
        xml_text,
    )
