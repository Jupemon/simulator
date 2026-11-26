#!/usr/bin/env python3
"""Report the highest world-Z point found in an SDF world.

Supports heightmap images and mesh vertex bounds from COLLADA (.dae), OBJ, and
ASCII STL files. Install Pillow to inspect heightmap images. Meshes are
interpreted in the coordinate convention used by their vertex data; this is
useful for generated Gazebo maps whose DAE up-axis metadata may be inconsistent
with the coordinates (the script warns when it sees that case).
"""

import argparse
import math
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def tag(el):
    return el.tag.rsplit("}", 1)[-1]


def child(el, name):
    return next((x for x in el if tag(x) == name), None)


def vec(el, name, default):
    node = child(el, name)
    if node is None or not node.text:
        return default
    vals = [float(x) for x in node.text.split()]
    return (vals + list(default))[:len(default)]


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


def transformed_z_bounds(matrix, bounds, scale_z=1.0):
    lo, hi = bounds
    vals = [matrix[2][0] * x + matrix[2][1] * y + matrix[2][2] * z + matrix[2][3]
            for x in (-1, 1) for y in (-1, 1) for z in (lo * scale_z, hi * scale_z)]
    return min(vals), max(vals)


def mesh_z_bounds(path):
    suffix = path.suffix.lower()
    if suffix == ".dae":
        root = ET.parse(path).getroot()
        arrays = [n for n in root.iter() if tag(n) == "float_array" and n.text
                  and "vert" in n.attrib.get("id", "").lower()]
        if not arrays:
            arrays = [n for n in root.iter() if tag(n) == "float_array" and n.text]
        coords = []
        for arr in arrays:
            stride = 3
            for accessor in root.iter():
                if tag(accessor) == "accessor" and accessor.attrib.get("source") == "#" + arr.attrib.get("id", ""):
                    stride = int(accessor.attrib.get("stride", "3"))
                    break
            values = [float(v) for v in arr.text.split()]
            if stride >= 3:
                coords.extend(values[i + 2] for i in range(0, len(values) - 2, stride))
        if not coords:
            raise ValueError("no 3D vertex coordinates found")
        up = next((n.text.strip() for n in root.iter() if tag(n) == "up_axis" and n.text), "Z_UP")
        return min(coords), max(coords), up
    if suffix == ".obj":
        zs = [float(line.split()[3]) for line in path.read_text(errors="replace").splitlines()
              if line.lstrip().startswith("v ") and len(line.split()) >= 4]
        if not zs:
            raise ValueError("no OBJ vertices found")
        return min(zs), max(zs), "Z_UP"
    if suffix == ".stl":
        data = path.read_bytes()
        # Binary STL: 80-byte header, uint32 count, then 50-byte triangles.
        if len(data) >= 84 and 84 + struct.unpack_from("<I", data, 80)[0] * 50 == len(data):
            count = struct.unpack_from("<I", data, 80)[0]
            zs = [struct.unpack_from("<f", data, 84 + i * 50 + 12 + j * 12 + 8)[0]
                  for i in range(count) for j in range(3)]
        else:
            zs = [float(m.group(1)) for m in re.finditer(rb"\bvertex\s+[-+0-9.eE]+\s+[-+0-9.eE]+\s+([-+0-9.eE]+)", data)]
        if not zs:
            raise ValueError("no STL vertices found")
        return min(zs), max(zs), "Z_UP"
    raise ValueError(f"unsupported mesh format: {suffix}")


def image_max(path):
    try:
        from PIL import Image
    except ImportError as exc:
        raise ValueError("heightmap found; install Pillow with: python3 -m pip install Pillow") from exc
    with Image.open(path) as image:
        return max(image.getdata()), (1 << (image.bits if hasattr(image, "bits") else 16)) - 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", type=Path, help="SDF world file (.sdf or .world)")
    parser.add_argument("--json", action="store_true", help="Emit JSON")
    args = parser.parse_args()
    world = args.world.expanduser().resolve()
    root = ET.parse(world).getroot()
    parent_map = {c: p for p in root.iter() for c in p}
    candidates = []
    warnings = []

    for geom in (n for n in root.iter() if tag(n) == "geometry"):
        base_matrix = world_matrix(geom, parent_map)
        mesh = next((n for n in geom if tag(n) == "mesh"), None)
        hm = next((n for n in geom if tag(n) == "heightmap"), None)
        if mesh is not None:
            uri = child(mesh, "uri")
            if uri is None or not uri.text:
                continue
            resource = uri.text.strip()
            if resource.startswith("file://"):
                path = Path(resource[7:])
            elif resource.startswith("model://"):
                warnings.append(f"cannot resolve model URI {resource} without Gazebo resource paths")
                continue
            else:
                path = (world.parent / resource).resolve()
            if not path.exists():
                warnings.append(f"mesh not found: {path}")
                continue
            try:
                lo, hi, up = mesh_z_bounds(path)
                scale = vec(mesh, "scale", (1, 1, 1))
                zlo, zhi = transformed_z_bounds(base_matrix, (lo, hi), scale[2])
                candidates.append((zhi, f"mesh {path} (source Z {hi:g} m, {up})"))
                if up != "Z_UP":
                    warnings.append(f"{path.name} declares {up}; this map's SDF may intentionally store vertical values in vertex Z")
            except (OSError, ValueError, ET.ParseError) as exc:
                warnings.append(f"could not read mesh {path}: {exc}")
        if hm is not None:
            uri = child(hm, "uri")
            size = child(hm, "size")
            if uri is None or not uri.text or size is None or not size.text:
                continue
            resource = uri.text.strip()
            if resource.startswith(("model://", "file://")):
                warnings.append(f"heightmap URI not resolved: {resource}")
                continue
            path = (world.parent / resource).resolve()
            try:
                hmax, pixel_max = image_max(path)
                dims = [float(x) for x in size.text.split()]
                vertical_size = dims[2]
                pos = child(hm, "pos")
                hm_z = float(pos.text.split()[2]) if pos is not None and pos.text else 0.0
                hm_matrix = mat_mul(base_matrix, pose_matrix((0, 0, hm_z, 0, 0, 0)))
                # SDF heightmaps map image values across the configured vertical size.
                top = transformed_z_bounds(hm_matrix, (-vertical_size / 2, -vertical_size / 2 + vertical_size * hmax / pixel_max))[1]
                candidates.append((top, f"heightmap {path} (highest image sample {hmax}/{pixel_max})"))
            except (OSError, ValueError, IndexError) as exc:
                warnings.append(f"could not read heightmap {path}: {exc}")

    for inc in (n for n in root.iter() if tag(n) == "include"):
        uri = child(inc, "uri")
        if uri is not None and uri.text:
            warnings.append(f"included model not inspected: {uri.text.strip()}")

    if not candidates:
        if args.json:
            import json
            print(json.dumps({"ok": False, "error": "No supported mesh or heightmap geometry found.", "warnings": list(dict.fromkeys(warnings))}))
        else:
            print("No supported mesh or heightmap geometry found.", file=sys.stderr)
            for warning in warnings:
                print("Warning:", warning, file=sys.stderr)
        return 2
    z, source = max(candidates, key=lambda x: x[0])
    if args.json:
        import json
        print(json.dumps({"ok": True, "z": z, "source": source, "warnings": list(dict.fromkeys(warnings))}))
    else:
        print(f"Highest supported world Z: {z:.3f} m")
        print(f"Source: {source}")
        for warning in dict.fromkeys(warnings):
            print("Warning:", warning, file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
