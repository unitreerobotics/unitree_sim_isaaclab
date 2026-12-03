# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Sub-assets of a scene USD that live on the network (http / https URLs, e.g. NVIDIA's Isaac asset server on S3):
find them, download them (recursively: downloaded layers and MDL modules bring their own dependencies) and point the
local copy of the scene at the downloaded files, so the task runs offline and the copy check covers them.

Downloads are kept in a shared cache (data/launcher/remote_cache/<host>/<path>) and hard-linked (else copied) into the
scene's own folder (assets/scenes/<scene>/remote/<host>/<path>): a URL is fetched once for every scene that uses it.
``omniverse://`` (Nucleus) paths cannot be fetched without a Nucleus server: they are reported, not downloaded.
"""

from __future__ import annotations

import os
import re
import shutil
import urllib.parse
import urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CACHE = os.path.join(REPO, "data", "launcher", "remote_cache")
LAYER_EXT = (".usd", ".usda", ".usdc")
_MDL_IMPORT = re.compile(r"\b(?:import|using)\s+((?:\.\.?::)*\w+(?:::\w+)*)")
_MDL_FILE = re.compile(r"""["']([^"'\n]+\.(?:png|jpe?g|exr|hdr|tga|bmp|tiff?|dds|ktx|mdl))["']""", re.I)
UA = "unitree-sim-launcher (USD task builder)"


def is_url(p: str) -> bool:
    """A network path ("scheme://..."; also "scheme:/..." as USD's dependency tools normalise it), not file:"""
    return isinstance(p, str) and re.match(r"^[A-Za-z][A-Za-z0-9+.-]+:/", p) is not None and not p.lower().startswith("file:")


def fetchable(url: str) -> bool:
    return urllib.parse.urlparse(url).scheme in ("http", "https")


def _asset_paths(layer) -> list:
    """Every asset path a layer mentions (composition arcs, asset attributes, metadata), as written."""
    from pxr import UsdUtils

    out = []

    def visit(p):
        if p:
            out.append(p)
        return p  # unchanged

    UsdUtils.ModifyAssetPaths(layer, visit)
    return out


def find_remote(local_layers) -> dict:
    """URL references of the given (local) layers: {"urls": [...], "unsupported": [...], "hosts": {...}}."""
    from pxr import Sdf

    urls, unsupported = set(), set()
    for path in local_layers:
        try:
            layer = Sdf.Layer.FindOrOpen(path)
        except Exception:  # noqa: BLE001
            continue
        if layer is None:
            continue
        for p in _asset_paths(layer):
            if is_url(p):
                (urls if fetchable(p) else unsupported).add(p)
    hosts = {}
    for u in urls:
        h = urllib.parse.urlparse(u).netloc
        hosts[h] = hosts.get(h, 0) + 1
    return {"urls": sorted(urls), "unsupported": sorted(unsupported), "hosts": hosts}


def _rel_path(url: str) -> str:
    """<host>/<path> of a URL (the local mirror path)."""
    u = urllib.parse.urlparse(url)
    path = urllib.parse.unquote(u.path).lstrip("/")
    return os.path.join(u.netloc, *[p for p in path.split("/") if p not in ("", ".", "..")])


def _fetch(url: str, timeout: float = 60.0) -> str:
    """The cached file of ``url`` (downloaded once)."""
    dst = os.path.join(CACHE, _rel_path(url))
    if os.path.isfile(dst) and os.path.getsize(dst) > 0:
        return dst
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    tmp = dst + ".part"
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=timeout) as r, open(tmp, "wb") as f:
        shutil.copyfileobj(r, f, 1 << 20)
    os.replace(tmp, dst)
    return dst


def _deps_of(url: str, local: str) -> list:
    """URLs a downloaded file depends on: a USD layer's asset paths, an MDL module's relative imports / textures."""
    deps = []
    low = local.lower()
    if low.endswith(LAYER_EXT):
        from pxr import Sdf

        layer = Sdf.Layer.FindOrOpen(local)
        if layer is not None:
            for p in _asset_paths(layer):
                if is_url(p):
                    deps.append(p)
                elif not os.path.isabs(p) and not p.startswith(("@", "<")):
                    deps.append(urllib.parse.urljoin(url, p.replace("\\", "/")))
    elif low.endswith(".mdl"):
        text = open(local, encoding="utf-8", errors="replace").read()
        for mod in _MDL_IMPORT.findall(text):
            parts = mod.split("::")
            prefix = ""
            while parts and parts[0] in (".", ".."):
                prefix += "../" if parts.pop(0) == ".." else ""
            if parts and parts[0] not in ("df", "state", "math", "base", "tex", "anno", "debug", "limits", "nvidia", "scene"):
                deps.append(urllib.parse.urljoin(url, prefix + parts[0] + ".mdl"))
        for rel in _MDL_FILE.findall(text):
            if "://" not in rel and not rel.startswith("/"):
                deps.append(urllib.parse.urljoin(url, rel))
    return deps


def download(urls, scene_dir: str, log=print) -> dict:
    """Download ``urls`` and everything they depend on into scene_dir/remote. Returns {"files": {url: local path},
    "failed": {url: error}, "bytes": total}. A dependency that does not exist on the server (an optional MDL import
    guess) is not an error unless the URL was referenced directly."""
    todo = [(u, True) for u in urls]
    files, failed, seen, total = {}, {}, set(), 0
    n = 0
    while todo:
        url, direct = todo.pop(0)
        url = urllib.parse.urldefrag(url)[0]
        if url in seen or not fetchable(url):
            continue
        seen.add(url)
        try:
            cached = _fetch(url)
        except Exception as e:  # noqa: BLE001
            if direct or not url.lower().endswith(".mdl"):
                failed[url] = str(e)[:200]
            continue
        dst = os.path.join(scene_dir, "remote", _rel_path(url))
        if not os.path.exists(dst):
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            try:
                os.link(cached, dst)  # the cache and the scene share the file
            except OSError:
                shutil.copy2(cached, dst)
        files[url] = dst
        total += os.path.getsize(dst)
        n += 1
        if n % 20 == 0 or n <= 3:
            log(f"    downloaded {n} files ({total / 1e6:.1f} MB) ... {url[-90:]}")
        for d in _deps_of(url, dst):
            if d not in seen:
                todo.append((d, False))
    return {"files": files, "failed": failed, "bytes": total}


def rewrite(layer_paths, files: dict) -> int:
    """Point the URL references of the given local layers at the downloaded files (relative paths). Returns the
    number of rewritten paths. Only layers inside the scene's copy are given (the source is never changed)."""
    from pxr import Sdf, UsdUtils

    n = 0
    for path in layer_paths:
        if not path.lower().endswith(LAYER_EXT):
            continue
        layer = Sdf.Layer.FindOrOpen(path)
        if layer is None:
            continue
        here = os.path.dirname(path)
        changed = [0]

        def fix(p, here=here):
            if is_url(p):
                local = files.get(urllib.parse.urldefrag(p)[0])
                if local:
                    changed[0] += 1
                    rel = os.path.relpath(local, here).replace(os.sep, "/")
                    return rel if rel.startswith(".") else "./" + rel
            return p

        UsdUtils.ModifyAssetPaths(layer, fix)
        if changed[0]:
            layer.Save()
            n += changed[0]
    return n


def remaining_urls(layer_paths) -> list:
    """URL references still in the given layers (after rewrite: what could not be downloaded)."""
    return find_remote(layer_paths)["urls"] + find_remote(layer_paths)["unsupported"]
