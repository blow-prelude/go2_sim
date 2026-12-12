#!/usr/bin/env python3
"""PCD 点云与 PCT 层析地图浏览器查看器。需要 Python 3.10+ 与 NumPy。

地图默认从工作空间 data/maps/ 与 data/tomogram/ 解析：
  --pcd 可传地图名（如 office_pgo_20261212_121009_zGM0Tp）或任意 PCD 路径；
  --pickle 可传层析图名或任意 pickle 路径；两者都不传时展示两个目录中最新的地图。
"""

import argparse
import codecs
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import os
from pathlib import Path
import pickle
import struct
import sys

try:
    import numpy as np
except ImportError:
    sys.exit("请先安装 NumPy：python -m pip install numpy")


WS = Path(os.environ.get("WS", Path(__file__).resolve().parents[1]))
PCD_DIR = WS / "data/maps"
TOMOGRAM_DIR = WS / "data/tomogram"
POINT_DTYPE = np.dtype("<f4")


def evenly_spaced(total, count):
    count = min(total, count)
    if count == 0:
        return np.empty(0, dtype=np.int64)
    return np.arange(count, dtype=np.int64) * total // count


def lzf_decode(data, expected):
    """Decode the LZF stream in a PCL binary_compressed PCD."""
    output = bytearray()
    cursor = 0
    while cursor < len(data):
        control = data[cursor]
        cursor += 1
        if control < 32:
            length = control + 1
            if cursor + length > len(data) or len(output) + length > expected:
                raise ValueError("PCD LZF 字面量长度无效")
            output.extend(data[cursor:cursor + length])
            cursor += length
            continue

        length = control >> 5
        if cursor + (length == 7) >= len(data):
            raise ValueError("PCD LZF 引用不完整")
        if length == 7:
            length += data[cursor]
            cursor += 1
        length += 2
        distance = ((control & 31) << 8) + data[cursor] + 1
        cursor += 1
        if distance > len(output) or len(output) + length > expected:
            raise ValueError("PCD LZF 引用越界")
        start = len(output) - distance
        if length <= distance:
            output.extend(output[start:start + length])
        else:
            block = output[start:]
            output.extend((block * ((length + distance - 1) // distance))[:length])

    if len(output) != expected:
        raise ValueError("PCD LZF 解压长度不匹配")
    return output


def pcd_header(source):
    header = {}
    for _ in range(64):
        line = source.readline(16385)
        if not line or len(line) > 16384:
            break
        if line.startswith(b"version https://git-lfs.github.com/spec/v1"):
            raise ValueError("该文件是 Git LFS 指针，请使用实际 PCD 文件")
        words = line.partition(b"#")[0].decode("ascii").split()
        if words:
            header[words[0].upper()] = words[1:]
            if words[0].upper() == "DATA":
                return header
    raise ValueError("PCD 文件头缺少 DATA")


def pcd_binary_fields(source, header, dtype, rows):
    mode = header["DATA"][0].lower()
    if mode == "binary":
        offset = source.tell()
        if source.seek(0, os.SEEK_END) - offset < rows * dtype.itemsize:
            raise ValueError("PCD 二进制数据不完整")
        source.seek(offset)
        try:
            source.fileno()
        except (AttributeError, io.UnsupportedOperation):
            array = np.frombuffer(source.read(rows * dtype.itemsize), dtype=dtype, count=rows)
        else:
            array = np.memmap(source, dtype=dtype, mode="r", offset=offset, shape=(rows,))
        return {i: array[name] for i, name in enumerate(dtype.names)}

    if mode != "binary_compressed":
        raise ValueError(f"不支持的 PCD DATA 类型 {mode}")
    lengths = source.read(8)
    if len(lengths) != 8:
        raise ValueError("PCD 压缩头不完整")
    packed_size, raw_size = struct.unpack("<II", lengths)
    fields = list(enumerate(dtype.names))
    if raw_size != rows * dtype.itemsize:
        fields = [(i, name) for i, name in fields if header["FIELDS"][i] != "_"]
        if raw_size != rows * sum(dtype[name].itemsize for _, name in fields):
            raise ValueError("PCD 压缩数据长度与文件头不符")
    offset = source.tell()
    if source.seek(0, os.SEEK_END) - offset < packed_size:
        raise ValueError("PCD 压缩数据不完整")
    source.seek(offset)
    raw = lzf_decode(source.read(packed_size), raw_size)
    columns = {}
    position = 0
    for index, name in fields:
        field = dtype[name]
        columns[index] = np.frombuffer(raw, dtype=field, count=rows, offset=position)
        position += rows * field.itemsize
    return columns


def read_pcd(source, limit):
    header = pcd_header(source)
    try:
        names = [name.lower() for name in header["FIELDS"]]
        sizes = list(map(int, header["SIZE"]))
        types = header["TYPE"]
        counts = list(map(int, header.get("COUNT", ["1"] * len(names))))
        if "POINTS" in header:
            rows = int(header["POINTS"][0])
        else:
            rows = int(header["WIDTH"][0]) * int(header.get("HEIGHT", ["1"])[0])
        if not (len(names) == len(sizes) == len(types) == len(counts)):
            raise ValueError("PCD 字段数量不一致")
        if rows <= 0 or any(count <= 0 for count in counts):
            raise ValueError("PCD 点数或字段 COUNT 无效")
        xyz = [names.index(axis) for axis in "xyz"]
        intensity = names.index("intensity") if "intensity" in names else xyz[2]
        indices = [*xyz, intensity]
        if any(counts[i] != 1 for i in indices):
            raise ValueError("PCD 坐标和强度字段必须是标量")
        kinds = {"F": "f", "U": "u", "I": "i"}
        fields = []
        for i, (size, kind, count) in enumerate(zip(sizes, types, counts)):
            field_type = np.dtype(f"<{kinds[kind.upper()]}{size}")
            field_name = f"f{i}"
            fields.append((field_name, field_type) if count == 1 else
                          (field_name, field_type, (count,)))
        dtype = np.dtype(fields)
        mode = header["DATA"][0].lower()
    except (IndexError, KeyError, TypeError) as exc:
        raise ValueError("PCD 文件头字段无效") from exc

    sample = np.arange(rows) if limit is None else evenly_spaced(rows, limit)
    if mode == "ascii":
        offsets = np.cumsum([0, *counts[:-1]])
        chosen_rows = set(sample.tolist())
        data_lines = (line for line in source if line.strip() and not line.lstrip().startswith(b"#"))
        selected = (line for index, line in enumerate(data_lines) if index in chosen_rows)
        points = np.loadtxt(selected, usecols=tuple(offsets[indices]), dtype=POINT_DTYPE, ndmin=2)
        if len(points) != len(sample):
            raise ValueError("PCD ASCII 数据不完整")
    else:
        columns = pcd_binary_fields(source, header, dtype, rows)
        points = np.column_stack([columns[i][sample] for i in indices]).astype(POINT_DTYPE)

    points = points[np.isfinite(points[:, :3]).all(axis=1)]
    points[:, 3] = np.where(np.isfinite(points[:, 3]), points[:, 3], 0)
    if not len(points):
        raise ValueError("PCD 抽样中没有有效的三维坐标")
    return points, rows, {"hasIntensity": "intensity" in names}


class TomogramUnpickler(pickle.Unpickler):
    """Allow NumPy numeric array constructors used by PCT's file format."""

    def find_class(self, module, name):
        if module == "numpy" and name in {"dtype", "ndarray"}:
            return getattr(np, name)
        if module.startswith(("numpy.core.", "numpy._core.")):
            core = np._core if hasattr(np, "_core") else np.core
            component = module.rsplit(".", 1)[-1]
            if component == "multiarray" and name in {"_reconstruct", "scalar"}:
                return getattr(core.multiarray, name)
            if component == "numeric" and name == "_frombuffer":
                return core.numeric._frombuffer
        if module == "_codecs" and name == "encode":
            return codecs.encode
        raise pickle.UnpicklingError(f"层析地图包含不支持的对象 {module}.{name}")


def read_tomogram(source, limit):
    content = TomogramUnpickler(source).load()
    if not isinstance(content, dict) or not {"data", "center", "resolution"} <= content.keys():
        raise ValueError("pickle 不是 PCT 层析地图")
    grid = np.asarray(content["data"])
    center = np.asarray(content["center"], dtype=np.float64).ravel()
    resolution = float(content["resolution"])
    if (grid.ndim != 4 or grid.shape[0] < 4 or grid.dtype.kind != "f"
            or center.size != 2 or not np.isfinite(center).all()
            or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError("PCT 网格形状、中心或分辨率无效")

    elevation = grid[3]
    costs = grid[0]
    _, nx, ny = elevation.shape
    counts = np.array([np.count_nonzero(np.isfinite(z) & (z > -99)) for z in elevation])
    total = int(counts.sum())
    if total == 0:
        raise ValueError("PCT 层析地图没有有效地面网格")
    budget = min(total, limit)
    # Reserve a sample for each populated layer when the budget permits.
    minimum = (counts > 0).astype(np.int64) if budget >= np.count_nonzero(counts) else np.zeros_like(counts)
    available = counts - minimum
    if available.sum():
        prefix = np.cumsum(available) * (budget - int(minimum.sum())) // int(available.sum())
        quotas = minimum + np.diff(prefix, prepend=0)
    else:
        quotas = minimum

    points = np.empty((budget, 4), dtype=POINT_DTYPE)
    layers = []
    start = 0
    for index, (z, cost, count) in enumerate(zip(elevation, costs, quotas)):
        count = int(count)
        if count == 0:
            continue
        indices = np.flatnonzero(np.isfinite(z) & (z > -99))
        chosen = indices[evenly_spaced(len(indices), count)]
        i, j = np.divmod(chosen, ny)
        layer = points[start:start + count]
        layer[:, 0] = (i - nx // 2) * resolution + center[0]
        layer[:, 1] = (j - ny // 2) * resolution + center[1]
        layer[:, 2] = z[i, j]
        values = cost[i, j]
        layer[:, 3] = np.where(np.isfinite(values), values, 0)
        layers.append({"index": index, "start": start, "count": count,
                       "height": [float(layer[:, 2].min()), float(layer[:, 2].max())]})
        start += count
    return points, total, {"layers": layers, "resolution": resolution,
                           "shape": [int(value) for value in elevation.shape]}


def newest(directory, suffix):
    if not directory.is_dir():
        return None
    files = [path for path in directory.rglob(f"*{suffix}")
             if path.is_file() and "patches" not in path.parts]
    return max(files, key=lambda path: path.stat().st_mtime) if files else None


def resolve_pcd(name):
    if name is None:
        return newest(PCD_DIR, ".pcd")
    path = Path(name).expanduser()
    candidates = [path, PCD_DIR / path, PCD_DIR / f"{name}.pcd", PCD_DIR / name / "map.pcd"]
    if path.is_dir():
        candidates.append(path / "map.pcd")
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise ValueError(f"找不到 PCD 地图 {name}（查找范围：{PCD_DIR}）")


def resolve_pickle(name):
    if name is None:
        return newest(TOMOGRAM_DIR, ".pickle")
    path = Path(name).expanduser()
    for candidate in (path, TOMOGRAM_DIR / path, TOMOGRAM_DIR / f"{name}.pickle"):
        if candidate.is_file():
            return candidate
    raise ValueError(f"找不到层析地图 {name}（查找范围：{TOMOGRAM_DIR}）")


def display_name(path):
    try:
        return str(path.resolve().relative_to(WS))
    except ValueError:
        return str(path)


def map_response(path, load, limit):
    print(f"正在读取 {display_name(path)} …", flush=True)
    with path.open("rb") as source:
        points, original_count, meta = load(source, limit)
    focus_min, focus_max = np.percentile(points, [1, 99], axis=0)
    meta.update(name=display_name(path), count=len(points), originalCount=original_count,
                minimum=points[:, :3].min(axis=0).tolist(),
                maximum=points[:, :3].max(axis=0).tolist(),
                focusMin=focus_min[:3].tolist(), focusMax=focus_max[:3].tolist(),
                scalar=[float(focus_min[3]), float(focus_max[3])])
    return meta, points.tobytes()


def serve(host, port, maps, payloads):
    meta = json.dumps(maps, ensure_ascii=False, allow_nan=False).encode("utf-8")
    routes = {"/": ("text/html; charset=utf-8", HTML.encode("utf-8")),
              "/api/maps": ("application/json; charset=utf-8", meta)}
    routes.update({f"/data/{key}": ("application/octet-stream", value)
                   for key, value in payloads.items()})

    class ViewerHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            response = routes.get(self.path.partition("?")[0])
            if response is None:
                self.send_error(404)
                return
            content_type, content = response
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(content)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *_):
            pass

    with ThreadingHTTPServer((host, port), ViewerHandler) as server:
        actual_port = server.server_address[1]
        url_host = "127.0.0.1" if host in {"0.0.0.0", "", "localhost"} else host
        print(f"浏览器打开 http://{url_host}:{actual_port}/", flush=True)
        if host in {"0.0.0.0", ""}:
            print(f"其他设备打开 http://<运行脚本的电脑的局域网 IP>:{actual_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


def main():
    parser = argparse.ArgumentParser(
        description="在浏览器中查看 PCD 点云与 PCT 层析地图",
        epilog=f"默认地图目录：{PCD_DIR} 与 {TOMOGRAM_DIR}")
    parser.add_argument("--pcd", metavar="MAP",
                        help="PCD 地图名或路径，默认 data/maps/ 下最新的 PCD")
    parser.add_argument("--pickle", metavar="MAP",
                        help="PCT 层析地图名或路径，默认 data/tomogram/ 下最新的 pickle")
    parser.add_argument("--host", default="127.0.0.1",
                        help="HTTP 监听地址，设为 0.0.0.0 允许其他局域网设备访问")
    parser.add_argument("--port", default=8765, type=int, help="HTTP 端口，默认 8765")
    parser.add_argument("--max-points", default=300_000, type=int, metavar="N",
                        help="每张地图发送给浏览器的最多点数，默认 300000")
    args = parser.parse_args()
    if not 1 <= args.max_points <= 2_000_000 or not 0 <= args.port <= 65535:
        parser.error("--max-points 须为 1 到 2000000，--port 须为 0 到 65535")
    maps, payloads = {}, {}
    try:
        sources = [("pcd", args.pcd, resolve_pcd, read_pcd),
                   ("tomogram", args.pickle, resolve_pickle, read_tomogram)]
        if args.pcd is not None or args.pickle is not None:
            sources = [source for source in sources if source[1] is not None]
        for key, name, resolve, load in sources:
            path = resolve(name)
            if path is not None:
                maps[key], payloads[key] = map_response(path, load, args.max_points)
        if not maps:
            parser.error(f"没有可显示的地图：{PCD_DIR} 下无 PCD，{TOMOGRAM_DIR} 下无 pickle")
        serve(args.host, args.port, maps, payloads)
    except (OSError, ValueError, EOFError, TypeError, pickle.UnpicklingError) as exc:
        parser.exit(1, f"地图查看器启动失败：{exc}\n")



HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Go2 地图查看器</title>
<style>
:root{color-scheme:dark;font-family:system-ui,"Microsoft YaHei",sans-serif;--text:#ecf5f3;--muted:#a4b7b8;--edge:#2c4248;--panel:#142329;--accent:#77e1d3}
*{box-sizing:border-box}body{margin:0;background:#101c21;color:var(--text)}
.app{display:grid;grid-template-columns:minmax(255px,305px) minmax(0,1fr);height:100dvh;min-height:520px}
aside{padding:24px 19px;overflow:auto;background:var(--panel);border-right:1px solid var(--edge)}
h1{font-size:22px;letter-spacing:.025em;margin:0 0 25px}h2{font-size:13px;color:var(--muted);font-weight:600;margin:0 0 9px}
section{margin-bottom:21px}.card{border:1px solid var(--edge);border-left:3px solid var(--swatch);border-radius:7px;padding:11px;margin-bottom:10px;background:#192b31}
.row{display:flex;align-items:center;justify-content:space-between;gap:8px}.row label{display:flex;align-items:center;gap:8px;font-size:13px;font-weight:660}input{accent-color:var(--accent);margin:0}
.filename{font-size:13px;overflow-wrap:anywhere;margin:7px 0 4px;color:var(--text)}.details{color:var(--muted);font-size:12px;line-height:1.5;font-variant-numeric:tabular-nums}.card select{margin-top:8px}
select,button{background:#203238;border:1px solid #3a5257;color:var(--text);border-radius:6px;font:inherit;font-size:13px;padding:7px 9px}
select{width:100%}button{cursor:pointer;white-space:nowrap}button:hover{border-color:var(--accent)}button:focus-visible,select:focus-visible,input:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
label[for=size]{color:var(--muted);font-size:13px}#size{width:100%;margin-top:8px}output{color:var(--text);font-size:12px}
main{position:relative;min-width:0;min-height:310px;overflow:hidden;background:#0c171b}
canvas{display:block;width:100%;height:100%;touch-action:none;cursor:grab}canvas:active{cursor:grabbing}canvas:focus-visible{outline:1px solid var(--accent);outline-offset:-2px}
.toolbar{position:absolute;top:14px;right:14px;display:flex;gap:6px}
.status{position:absolute;bottom:13px;left:14px;right:14px;display:flex;justify-content:space-between;gap:8px;pointer-events:none;color:#c1d4d6;font-size:12px}
.status span{background:#101e24e8;border:1px solid var(--edge);border-radius:5px;padding:6px 8px}
#notice{position:absolute;left:50%;top:48%;transform:translate(-50%,-50%);background:#152a30;border:1px solid var(--edge);padding:13px 19px;border-radius:8px;max-width:80%;font-size:14px}
[hidden]{display:none!important}
@media(max-width:700px){.app{grid-template-columns:1fr;grid-template-rows:minmax(360px,64dvh) auto;height:auto}main{grid-row:1}aside{grid-row:2;border-right:0;border-top:1px solid var(--edge);padding:17px}.status span:first-child{display:none}h1{margin-bottom:12px}.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:8px}.card{margin:0}}
</style>
</head>
<body>
<div class="app">
<aside>
  <h1>Go2 地图查看器</h1>
  <section><h2>地图图层</h2><div class="cards" id="maps"></div></section>
  <section id="layer-controls" hidden>
    <h2><label for="layers">PCT 切片</label></h2>
    <select id="layers"><option value="">全部切片</option></select>
  </section>
  <section>
    <div class="row"><label for="size">点大小</label><output id="point-size" for="size">2</output></div>
    <input id="size" type="range" min="1" max="9" value="2">
  </section>
</aside>
<main>
  <canvas id="scene" tabindex="0" aria-label="三维地图，方向键旋转，加减键缩放"></canvas>
  <div class="toolbar">
    <button id="fit" type="button">完整范围</button>
    <button id="top" type="button">俯视</button>
    <button id="orbit" type="button">斜视</button>
  </div>
  <div class="status"><span>拖动旋转 · 右键或 Shift 拖动平移 · 滚轮或双指缩放</span><span id="scale">—</span></div>
  <div id="notice" role="status">正在加载地图…</div>
</main>
</div>
<script>
"use strict";
const element = id => document.getElementById(id);
const canvas = element("scene");
const notice = element("notice");
const scaleText = element("scale");
const layerSelect = element("layers");
const pointSize = element("size");
const fmt = new Intl.NumberFormat("zh-CN");
const maps = {};
const colors = {
  pcd: {title: "PCD 点云", accent: "#77e1d3", low: [.19, .48, .57], high: [.69, 1, .91]},
  tomogram: {title: "PCT 层析地图", accent: "#d8a8ff", low: [.39, .36, .9], high: [1, .59, .42]}
};
const camera = {yaw: .7, pitch: .68, center: [0, 0, 0], span: 10, depth: 100};
const position = new Map();
let framePending = false;
let renderReady = false;
const gl = canvas.getContext("webgl", {alpha:false, antialias:false, preserveDrawingBuffer:true});
let program, attributes, uniforms;

function shader(kind, source) {
  const item = gl.createShader(kind);
  gl.shaderSource(item, source);
  gl.compileShader(item);
  if (!gl.getShaderParameter(item, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(item));
  return item;
}
function setup() {
  if (!gl) throw Error("浏览器无法使用 WebGL。请在支持 WebGL 的浏览器里打开地图。");
  program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, [
    "attribute vec4 point;",
    "uniform vec3 center, right, up, view, lowColor, highColor;",
    "uniform vec2 extent, range;",
    "uniform float depth, size, useScalar;",
    "varying vec3 color;",
    "void main() {",
    "  vec3 delta = point.xyz - center;",
    "  gl_Position = vec4(dot(delta,right)/extent.x,dot(delta,up)/extent.y,-dot(delta,view)/depth,1.0);",
    "  gl_PointSize = size;",
    "  float value = mix(point.z,point.w,useScalar);",
    "  float t = clamp((value-range.x)/max(range.y-range.x,0.0001),0.0,1.0);",
    "  color = mix(lowColor,highColor,t);",
    "}"
  ].join("\n")));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, [
    "precision mediump float;",
    "varying vec3 color;",
    "void main() {",
    "  vec2 uv = gl_PointCoord - 0.5;",
    "  if (dot(uv,uv) > 0.25) discard;",
    "  gl_FragColor = vec4(color,1.0);",
    "}"
  ].join("\n")));
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  attributes = {point: gl.getAttribLocation(program, "point")};
  const names = ["center","right","up","view","lowColor","highColor","extent","range","depth","size","useScalar"];
  uniforms = Object.fromEntries(names.map(name => [name, gl.getUniformLocation(program,name)]));
  gl.enableVertexAttribArray(attributes.point);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
}
function vectors() {
  const cy = Math.cos(camera.yaw), sy = Math.sin(camera.yaw);
  const cp = Math.cos(camera.pitch), sp = Math.sin(camera.pitch);
  return {right:[cy,sy,0], up:[-sy*sp,cy*sp,cp], view:[sy*cp,-cy*cp,sp]};
}
function requestDraw() {
  if (!framePending && renderReady) {
    framePending = true;
    requestAnimationFrame(draw);
  }
}
function visible() {
  return Object.values(maps).filter(map => map.enabled.checked);
}
function rangeFor(map) {
  return map.mode.value === "scalar" ? map.meta.scalar : [map.meta.minimum[2],map.meta.maximum[2]];
}
function draw() {
  framePending = false;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const width = Math.max(1,Math.round(canvas.clientWidth*dpr));
  const height = Math.max(1,Math.round(canvas.clientHeight*dpr));
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  gl.viewport(0,0,width,height);
  gl.clearColor(.043,.078,.09,1);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  const axes = vectors(), aspect = width / height;
  gl.uniform3fv(uniforms.center,camera.center);
  gl.uniform3fv(uniforms.right,axes.right);
  gl.uniform3fv(uniforms.up,axes.up);
  gl.uniform3fv(uniforms.view,axes.view);
  gl.uniform2f(uniforms.extent,camera.span * Math.max(1,aspect),camera.span * Math.max(1,1/aspect));
  gl.uniform1f(uniforms.depth,camera.depth);
  let total = 0;
  for (const map of visible()) {
    let start = 0, count = map.meta.count;
    if (map.key === "tomogram" && layerSelect.value !== "") {
      const layer = map.meta.layers.find(item => item.index === Number(layerSelect.value));
      if (layer) ({start,count} = layer);
    }
    gl.bindBuffer(gl.ARRAY_BUFFER,map.buffer);
    gl.vertexAttribPointer(attributes.point,4,gl.FLOAT,false,16,0);
    gl.uniform3fv(uniforms.lowColor,map.style.low);
    gl.uniform3fv(uniforms.highColor,map.style.high);
    gl.uniform2fv(uniforms.range,rangeFor(map));
    gl.uniform1f(uniforms.size,Math.max(1,Number(pointSize.value)*dpr));
    gl.uniform1f(uniforms.useScalar,map.mode.value === "scalar" ? 1 : 0);
    gl.drawArrays(gl.POINTS,start,count);
    total += count;
  }
  const span = 2 * camera.span * Math.max(1,aspect);
  scaleText.textContent = fmt.format(total) + " 点 · 视野宽 " + span.toFixed(span < 5 ? 2 : 1) + " m";
  canvas.dataset.renderedPoints = String(total);
}
function fit(fullExtent = false) {
  let active = visible();
  if (!active.length) active = Object.values(maps);
  if (!active.length) return;
  const low = fullExtent ? "minimum" : "focusMin";
  const high = fullExtent ? "maximum" : "focusMax";
  const min = [0,1,2].map(i => Math.min(...active.map(map => map.meta[low][i])));
  const max = [0,1,2].map(i => Math.max(...active.map(map => map.meta[high][i])));
  camera.center = min.map((value,i) => (value+max[i]) / 2);
  const diagonal = Math.hypot(...max.map((value,i) => value-min[i]));
  camera.span = Math.max(diagonal * .55,.25);
  camera.depth = Math.max(diagonal * 6,3);
  requestDraw();
}
function move(dx,dy) {
  const {right,up} = vectors();
  const scale = 2 * camera.span / Math.max(1,Math.min(canvas.clientHeight,canvas.clientWidth));
  camera.center = camera.center.map((value,i) => value + scale * (-dx * right[i] + dy * up[i]));
}
function zoom(factor) {
  camera.span = Math.max(.015,Math.min(camera.depth*100,camera.span*factor));
}
function rotate(dx,dy) {
  camera.yaw -= dx * .007;
  camera.pitch = Math.max(-Math.PI/2,Math.min(Math.PI/2,camera.pitch + dy * .007));
}
function option(value,label) {
  const item = document.createElement("option");
  item.value = value;
  item.textContent = label;
  return item;
}
function addMap(key,meta,buffer) {
  const style = colors[key];
  const card = document.createElement("div");
  card.className = "card";
  card.style.setProperty("--swatch",style.accent);
  const header = document.createElement("div");
  header.className = "row";
  const label = document.createElement("label");
  const enabled = document.createElement("input");
  enabled.type = "checkbox";
  enabled.checked = true;
  enabled.addEventListener("change",requestDraw);
  label.append(enabled,style.title);
  header.append(label);
  const filename = document.createElement("div");
  filename.className = "filename";
  filename.textContent = meta.name;
  const details = document.createElement("div");
  details.className = "details";
  details.textContent = fmt.format(meta.count) + " / " + fmt.format(meta.originalCount) + " 点";
  if (key === "tomogram") {
    details.textContent += " · " + meta.resolution + " m 网格";
    element("layer-controls").hidden = false;
    for (const layer of meta.layers) {
      const [min,max] = layer.height;
      layerSelect.append(option(layer.index,"切片 " + layer.index + " · " +
        min.toFixed(2) + " 至 " + max.toFixed(2) + " m"));
    }
  }
  const mode = document.createElement("select");
  mode.setAttribute("aria-label",style.title + "着色");
  mode.append(option("height","按高程着色"));
  if (key === "tomogram" || meta.hasIntensity) {
    mode.append(option("scalar", key === "tomogram" ? "按导航代价着色" : "按反射强度着色"));
  }
  if (key === "tomogram") mode.value = "scalar";
  mode.addEventListener("change",requestDraw);
  card.append(header,filename,details,mode);
  element("maps").append(card);
  maps[key] = {key,meta,buffer,style,enabled,mode};
}

canvas.addEventListener("contextmenu",event => event.preventDefault());
canvas.addEventListener("pointerdown",event => {
  canvas.setPointerCapture(event.pointerId);
  position.set(event.pointerId,[event.clientX,event.clientY]);
});
canvas.addEventListener("pointermove",event => {
  const old = position.get(event.pointerId);
  if (!old) return;
  const next = [event.clientX,event.clientY];
  const dx = next[0]-old[0], dy = next[1]-old[1];
  if (position.size === 2) {
    const other = [...position].find(([id]) => id !== event.pointerId)[1];
    const distance = point => Math.hypot(point[0]-other[0],point[1]-other[1]);
    zoom(Math.max(1,distance(old))/Math.max(1,distance(next)));
    move(dx/2,dy/2);
  } else if (event.shiftKey || (event.buttons & 6)) {
    move(dx,dy);
  } else {
    rotate(dx,dy);
  }
  position.set(event.pointerId,next);
  requestDraw();
});
for (const event of ["pointerup","pointercancel","lostpointercapture"]) {
  canvas.addEventListener(event,event => position.delete(event.pointerId));
}
canvas.addEventListener("wheel",event => {
  event.preventDefault();
  const units = event.deltaMode === 1 ? 18 : event.deltaMode === 2 ? 120 : 1;
  zoom(Math.exp(Math.max(-1,Math.min(1,event.deltaY * units * .001))));
  requestDraw();
},{passive:false});
canvas.addEventListener("keydown",event => {
  const actions = {"ArrowLeft":() => rotate(16,0),"ArrowRight":() => rotate(-16,0),
    "ArrowUp":() => rotate(0,16),"ArrowDown":() => rotate(0,-16),
    "+":() => zoom(.85),"-":() => zoom(1.18),"=":() => zoom(.85)};
  if (!actions[event.key]) return;
  event.preventDefault();
  actions[event.key]();
  requestDraw();
});
element("fit").addEventListener("click",() => fit(true));
element("top").addEventListener("click",() => {camera.yaw=0;camera.pitch=Math.PI/2;requestDraw();});
element("orbit").addEventListener("click",() => {camera.yaw=.7;camera.pitch=.68;requestDraw();});
pointSize.addEventListener("input",() => {element("point-size").value=pointSize.value;requestDraw();});
layerSelect.addEventListener("change",() => {
  maps.tomogram.enabled.checked = true;
  requestDraw();
});
new ResizeObserver(requestDraw).observe(canvas);
canvas.addEventListener("webglcontextlost",event => {
  event.preventDefault();
  renderReady = false;
  notice.textContent = "WebGL 上下文已断开。";
  notice.hidden = false;
});
canvas.addEventListener("webglcontextrestored",() => location.reload());

async function load() {
  setup();
  const response = await fetch("/api/maps");
  if (!response.ok) throw Error("无法读取地图信息");
  const descriptors = await response.json();
  const datasets = await Promise.all(Object.entries(descriptors).map(async ([key,meta]) => {
    const data = await fetch("/data/" + key);
    if (!data.ok) throw Error("无法读取 " + meta.name);
    const points = new Float32Array(await data.arrayBuffer());
    if (points.length !== meta.count * 4) throw Error(meta.name + " 数据长度不完整");
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
    gl.bufferData(gl.ARRAY_BUFFER,points,gl.STATIC_DRAW);
    return [key,meta,buffer];
  }));
  for (const [key,meta,buffer] of datasets) addMap(key,meta,buffer);
  renderReady = true;
  fit();
  notice.hidden = true;
}
load().catch(error => {notice.textContent = error.message;notice.hidden = false;});
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()

