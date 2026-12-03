#!/usr/bin/env python3
"""Shoot a vertical ray downward in an SDF world and report ground hits.

Supports mesh geometry from COLLADA (.dae), OBJ, and ASCII STL files, and
heightmap geometry from image files (requires Pillow for heightmaps).
Requires numpy. Run on a world file (static SDF analysis, no running Gazebo needed).
"""

import argparse
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def tag(el):
    return el.tag.rsplit("}", 1)[-1]


def child(el, name):
    return next((x for x in el if tag(x) == name), None)


def vec(el, name, default):
    node = child(el, name)
    if node is None or not node.text:
        return default
    vals = [float(x) for x in node.text.split()]
    return (vals + list(default))[: len(default)]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def pose_matrix(pose):
    x, y, z, roll, pitch, yaw = pose
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0, 0, 0, 1],
    ]


def ancestors(el, parent_map):
    chain = []
    while el is not None:
        chain.append(el)
        el = parent_map.get(el)
    return list(reversed(chain))


def world_matrix(el, parent_map):
    result = pose_matrix((0, 0, 0, 0, 0, 0))
    for node in ancestors(el, parent_map):
        if tag(node) in {"model", "link", "visual", "collision", "sensor"}:
            result = mat_mul(result, pose_matrix(vec(node, "pose", (0, 0, 0, 0, 0, 0))))
    return result


def inv_matrix(m):
    # rigid-ish 4x4 inverse
    r = np.array(m[:3][:3] if False else [row[:3] for row in m[:3]], dtype=float)
    t = np.array([m[0][3], m[1][3], m[2][3]], dtype=float)
    rt = r.T
    it = -rt @ t
    out = np.eye(4)
    out[:3, :3] = rt
    out[:3, 3] = it
    return out


def load_mesh_triangles(path: Path):
    suffix = path.suffix.lower()
    if suffix == ".dae":
        root = ET.parse(path).getroot()
        # collect positions by id
        src = {}
        for node in root.iter():
            if tag(node) == "source" and node.attrib.get("id"):
                arr = next((c for c in node if tag(c) == "float_array" and c.text), None)
                if arr is None:
                    continue
                acc = next((c for c in node if tag(c) == "technique_common"), None)
                accessor = next((c for c in acc if tag(c) == "accessor"), None) if acc is not None else None
                stride = int(accessor.attrib.get("stride", "3")) if accessor is not None else 3
                vals = np.fromstring(arr.text, sep=" ", dtype=np.float64)
                if stride >= 3 and vals.size >= 3:
                    src[node.attrib["id"]] = vals.reshape(-1, stride)[:, :3]
        verts = None
        # find triangles/polylist
        tris = []
        for prim_name in ("triangles", "polylist"):
            for prim in root.iter():
                if tag(prim) != prim_name:
                    continue
                inputs = [c for c in prim if tag(c) == "input"]
                pos_input = next((i for i in inputs if i.attrib.get("semantic") == "VERTEX"), None)
                if pos_input is None:
                    pos_input = next((i for i in inputs if i.attrib.get("semantic") == "POSITION"), None)
                if pos_input is None:
                    continue
                src_id = pos_input.attrib["source"].lstrip("#")
                # resolve vertices node
                vtx = next((n for n in root.iter() if tag(n) == "vertices" and n.attrib.get("id") == src_id), None)
                if vtx is not None:
                    p_in = next((i for i in vtx if tag(i) == "input" and i.attrib.get("semantic") == "POSITION"), None)
                    if p_in is not None:
                        src_id = p_in.attrib["source"].lstrip("#")
                if src_id not in src:
                    continue
                verts = src[src_id]
                pnode = next((c for c in prim if tag(c) == "p" and c.text), None)
                if pnode is None:
                    continue
                idx = np.fromstring(pnode.text, sep=" ", dtype=np.int64)
                # offset/stride
                max_offset = max(int(i.attrib.get("offset", "0")) for i in inputs)
                stride = max_offset + 1
                pos_offset = int(pos_input.attrib.get("offset", "0"))
                if prim_name == "triangles":
                    count = int(prim.attrib.get("count", "0"))
                    idx = idx.reshape(count, 3, stride)
                    tris.append(verts[idx[:, :, pos_offset]])
                else:
                    vcount_node = next((c for c in prim if tag(c) == "vcount" and c.text), None)
                    if vcount_node is None:
                        continue
                    vcounts = np.fromstring(vcount_node.text, sep=" ", dtype=np.int64)
                    cursor = 0
                    for vc in vcounts:
                        poly = idx[cursor : cursor + vc * stride].reshape(vc, stride)[:, pos_offset]
                        for i in range(1, vc - 1):
                            tris.append(verts[[poly[0], poly[i], poly[i + 1]]])
                        cursor += vc * stride
        if not tris:
            # fallback: any float_array with stride>=3 as triangle soup in order? risky; fallback to vertices
            arrays = [n for n in root.iter() if tag(n) == "float_array" and n.text]
            for arr in arrays:
                vals = np.fromstring(arr.text, sep=" ", dtype=np.float64)
                if vals.size >= 9 and vals.size % 3 == 0:
                    pts = vals.reshape(-1, 3)
                    ntri = (pts.shape[0] // 3) * 3
                    tris.append(pts[:ntri].reshape(-1, 3, 3))
                    break
        if not tris:
            raise ValueError("no DAE triangles found")
        return np.concatenate(tris, axis=0)

    if suffix == ".obj":
        vs, faces = [], []
        for line in path.read_text(errors="replace").splitlines():
            if line.startswith("v "):
                p = line.split()
                vs.append([float(p[1]), float(p[2]), float(p[3])])
            elif line.startswith("f "):
                idx = [int(tok.split("/")[0]) - 1 for tok in line.split()[1:]]
                for i in range(1, len(idx) - 1):
                    faces.append([idx[0], idx[i], idx[i + 1]])
        if not faces:
            raise ValueError("no OBJ faces found")
        v = np.array(vs, dtype=np.float64)
        f = np.array(faces, dtype=np.int64)
        return v[f]

    if suffix == ".stl":
        data = path.read_bytes()
        if len(data) >= 84 and 84 + struct.unpack_from("<I", data, 80)[0] * 50 == len(data):
            count = struct.unpack_from("<I", data, 80)[0]
            tris = np.empty((count, 3, 3), dtype=np.float64)
            for i in range(count):
                base = 84 + i * 50 + 12
                for j in range(3):
                    tris[i, j] = struct.unpack_from("<3f", data, base + j * 12)
            return tris
        nums = [float(m.group(1)) for m in re.finditer(rb"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", data)]
        # regex above gives groups differently - fix
        m = re.findall(rb"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", data)
        if not m:
            raise ValueError("no STL vertices found")
        pts = np.array([[float(a), float(b), float(c)] for a, b, c in m], dtype=np.float64)
        return pts.reshape(-1, 3, 3)

    raise ValueError(f"unsupported mesh format: {suffix}")


def ray_down_intersections(tris_world, x, y, z0):
    # tris_world: (N,3,3)
    v0, v1, v2 = tris_world[:, 0], tris_world[:, 1], tris_world[:, 2]
    # 2D barycentric in XY for point (x,y)
    d00 = (v1[:, 0] - v0[:, 0]) * (v1[:, 0] - v0[:, 0]) + (v1[:, 1] - v0[:, 1]) * (v1[:, 1] - v0[:, 1])
    d01 = (v1[:, 0] - v0[:, 0]) * (v2[:, 0] - v0[:, 0]) + (v1[:, 1] - v0[:, 1]) * (v2[:, 1] - v0[:, 1])
    d11 = (v2[:, 0] - v0[:, 0]) * (v2[:, 0] - v0[:, 0]) + (v2[:, 1] - v0[:, 1]) * (v2[:, 1] - v0[:, 1])
    d20 = (x - v0[:, 0]) * (v1[:, 0] - v0[:, 0]) + (y - v0[:, 1]) * (v1[:, 1] - v0[:, 1])
    d21 = (x - v0[:, 0]) * (v2[:, 0] - v0[:, 0]) + (y - v0[:, 1]) * (v2[:, 1] - v0[:, 1])
    denom = d00 * d11 - d01 * d01
    valid = np.abs(denom) > 1e-18
    v = np.zeros(len(tris_world))
    w = np.zeros(len(tris_world))
    v[valid] = (d11[valid] * d20[valid] - d01[valid] * d21[valid]) / denom[valid]
    w[valid] = (d00[valid] * d21[valid] - d01[valid] * d20[valid]) / denom[valid]
    u = 1.0 - v - w
    hit = valid & (u >= -1e-9) & (v >= -1e-9) & (w >= -1e-9)
    if not np.any(hit):
        return np.array([])
    z = u[hit] * v0[hit, 2] + v[hit] * v1[hit, 2] + w[hit] * v2[hit, 2]
    return z[z <= z0 + 1e-9]


def _load_heightmap(path: Path):
    try:
        from PIL import Image
    except ImportError as exc:
        raise ValueError("heightmap found; install Pillow with: python3 -m pip install Pillow") from exc
    with Image.open(path) as image:
        arr = np.array(image)
    if arr.ndim == 3:
        arr = arr[:, :, 0]
    arr = arr.astype(np.float64)
    if np.issubdtype(np.array(Image.open(path)).dtype, np.uint16) or arr.max() > 255:
        pixel_max = 65535.0
    else:
        pixel_max = 255.0
    # Use actual dtype range where possible
    try:
        from PIL import Image as _I
        with _I.open(path) as im:
            if im.mode in ("I;16", "I;16B", "I;16L", "I"):
                pixel_max = 65535.0
            elif im.mode == "L":
                pixel_max = 255.0
    except Exception:
        pass
    return arr, pixel_max


def ray_down_heightmap(arr, pixel_max, size_xyz, hm_matrix_inv, x, y, z0):
    """Return world Z intersections for a heightmap at world (x,y), below z0."""
    sx, sy, sz = size_xyz
    # Transform world ray origin to heightmap-local coords
    p = hm_matrix_inv @ np.array([x, y, z0, 1.0], dtype=np.float64)
    lx, ly = float(p[0]), float(p[1])
    # Heightmap covers [-sx/2,sx/2] x [-sy/2,sy/2] in local frame
    if lx < -sx / 2 or lx > sx / 2 or ly < -sy / 2 or ly > sy / 2:
        return np.array([])
    H, W = arr.shape[:2]
    # Gazebo heightmap: image maps over the XY plane. Row 0 corresponds to +Y (north edge).
    col = (lx + sx / 2) / sx * (W - 1)
    row = (1.0 - (ly + sy / 2) / sy) * (H - 1)
    r = int(np.clip(round(row), 0, H - 1))
    c = int(np.clip(round(col), 0, W - 1))
    val = float(arr[r, c])
    local_z = -sz / 2 + (val / pixel_max) * sz
    # Transform local surface point back to world
    world_pt = np.linalg.inv(hm_matrix_inv) @ np.array([lx, ly, local_z, 1.0], dtype=np.float64)
    wz = float(world_pt[2])
    if wz <= z0 + 1e-9:
        return np.array([wz])
    return np.array([])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("world", type=Path)
    ap.add_argument("--x", type=float, required=True, help="World X coordinate")
    ap.add_argument("--y", type=float, required=True, help="World Y coordinate")
    ap.add_argument("--z", type=float, default=None, help="Ray origin Z (default: highest supported world Z + 10)")
    ap.add_argument("--all", action="store_true", help="Print all downward hits, not just the highest below origin")
    ap.add_argument("--json", action="store_true", help="Emit JSON")
    args = ap.parse_args()

    world = args.world.expanduser().resolve()
    root = ET.parse(world).getroot()
    parent_map = {c: p for p in root.iter() for c in p}
    warnings = []
    hits = []  # (z, source)
    highest_z = -float("inf")
    highest_src = None

    for geom in (n for n in root.iter() if tag(n) == "geometry"):
        base_matrix = world_matrix(geom, parent_map)

        mesh = next((n for n in geom if tag(n) == "mesh"), None)
        if mesh is not None:
            uri = child(mesh, "uri")
            if uri is not None and uri.text:
                resource = uri.text.strip()
                if resource.startswith("model://"):
                    warnings.append(f"cannot resolve model URI {resource}")
                else:
                    path = Path(resource[7:]) if resource.startswith("file://") else (world.parent / resource).resolve()
                    if not path.exists():
                        warnings.append(f"mesh not found: {path}")
                    else:
                        try:
                            tris = load_mesh_triangles(path)
                            scale = vec(mesh, "scale", (1, 1, 1))
                            tris = tris * np.array(scale, dtype=np.float64)
                            M = np.array(base_matrix, dtype=np.float64)
                            ones = np.ones((tris.shape[0] * 3, 1), dtype=np.float64)
                            pts = tris.reshape(-1, 3)
                            pts_h = np.hstack([pts, ones])
                            pts_w = (M @ pts_h.T).T[:, :3]
                            tris_w = pts_w.reshape(-1, 3, 3)
                            zmax_local = float(tris_w[:, :, 2].max())
                            if zmax_local > highest_z:
                                highest_z = zmax_local
                                highest_src = str(path)
                            hits.append(("mesh", path, tris_w))
                        except Exception as exc:
                            warnings.append(f"could not read mesh {path}: {exc}")

        hm = next((n for n in geom if tag(n) == "heightmap"), None)
        if hm is not None:
            uri = child(hm, "uri")
            size_node = child(hm, "size")
            if uri is not None and uri.text and size_node is not None and size_node.text:
                resource = uri.text.strip()
                if resource.startswith(("model://", "file://")) and resource.startswith("model://"):
                    warnings.append(f"cannot resolve heightmap URI {resource} without Gazebo resource paths")
                else:
                    path = Path(resource[7:]) if resource.startswith("file://") else (world.parent / resource).resolve()
                    if not path.exists():
                        warnings.append(f"heightmap not found: {path}")
                    else:
                        try:
                            arr, pixel_max = _load_heightmap(path)
                            dims = [float(x) for x in size_node.text.split()]
                            size_xyz = (dims[0], dims[1], dims[2])
                            pos_node = child(hm, "pos")
                            hm_pos = [float(x) for x in pos_node.text.split()] if pos_node is not None and pos_node.text else [0.0, 0.0, 0.0]
                            hm_matrix = mat_mul(base_matrix, pose_matrix((hm_pos[0], hm_pos[1], hm_pos[2], 0, 0, 0)))
                            hm_matrix_np = np.array(hm_matrix, dtype=np.float64)
                            hmax = float(arr.max())
                            top_local = -size_xyz[2] / 2 + size_xyz[2] * hmax / pixel_max
                            bottom_local = -size_xyz[2] / 2
                            # compute world Z bounds by transforming corners
                            corners = np.array([[x, y, z, 1.0]
                                                for x in (-size_xyz[0] / 2, size_xyz[0] / 2)
                                                for y in (-size_xyz[1] / 2, size_xyz[1] / 2)
                                                for z in (bottom_local, top_local)], dtype=np.float64)
                            world_corners = (hm_matrix_np @ corners.T).T
                            zhi = float(world_corners[:, 2].max())
                            if zhi > highest_z:
                                highest_z = zhi
                                highest_src = str(path)
                            hits.append(("heightmap", path, (arr, pixel_max, size_xyz, hm_matrix_np)))
                        except Exception as exc:
                            warnings.append(f"could not read heightmap {path}: {exc}")

    if not hits:
        if args.json:
            import json
            print(json.dumps({"ok": False, "error": "No supported mesh or heightmap geometry found.", "warnings": list(dict.fromkeys(warnings))}))
        else:
            print("No supported mesh or heightmap geometry found.", file=sys.stderr)
            for w in warnings:
                print("Warning:", w, file=sys.stderr)
        return 2

    z0 = args.z if args.z is not None else (highest_z + 10.0)
    intersections = []
    for kind, path, data in hits:
        if kind == "mesh":
            zs = ray_down_intersections(data, args.x, args.y, z0)
        else:
            arr, pixel_max, size_xyz, hm_matrix_np = data
            zs = ray_down_heightmap(arr, pixel_max, size_xyz, np.linalg.inv(hm_matrix_np), args.x, args.y, z0)
        for z in zs:
            intersections.append((float(z), str(path)))
    intersections.sort(key=lambda t: t[0], reverse=True)

    if args.json:
        import json
        payload = {
            "ok": bool(intersections),
            "x": args.x, "y": args.y, "originZ": z0,
            "highestWorldZ": highest_z,
            "intersections": [{"z": z, "source": src} for z, src in intersections],
            "warnings": list(dict.fromkeys(warnings)),
        }
        if not intersections:
            payload["error"] = "No downward intersection found below origin."
        print(json.dumps(payload))
        return 0 if intersections else 1

    print(f"Ray origin: ({args.x}, {args.y}, {z0}) downward")
    if args.z is None:
        print(f"Origin Z defaulted to highest supported world Z + 10 = {highest_z:.3f} + 10 = {z0:.3f} m")
    if not intersections:
        print("No downward intersection found below origin.")
        for w in dict.fromkeys(warnings):
            print("Warning:", w, file=sys.stderr)
        return 1
    if args.all:
        print(f"Intersections below origin ({len(intersections)}):")
        for z, src in intersections:
            print(f"  z={z:.6f} m  {src}")
    else:
        z, src = intersections[0]
        print(f"Highest solid ground hit: z={z:.6f} m")
        print(f"Source: {src}")
        below = [i for i in intersections if i[0] < z - 1e-6]
        if below:
            print(f"( {len(below)} lower intersection(s) below; use --all to list )")
    for w in dict.fromkeys(warnings):
        print("Warning:", w, file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
