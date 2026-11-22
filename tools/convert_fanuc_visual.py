"""Convert the official FANUC M-710iC/70 COLLADA visual links into colored STL parts.

Only Python's standard library is required. Run from the repository root.
"""

from __future__ import annotations

import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1] / "data" / "cad" / "FANUC-M-710iC-70"
SOURCE = ROOT / "visual"
OUTPUT = ROOT / "visual_stl"
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def convert(name: str) -> list[dict]:
    tree = ET.parse(SOURCE / f"{name}.dae")
    root = tree.getroot()
    mesh = root.find(".//c:library_geometries/c:geometry/c:mesh", NS)
    assert mesh is not None

    vertices = mesh.find("c:vertices", NS)
    assert vertices is not None
    vertex_input = vertices.find("c:input[@semantic='POSITION']", NS)
    assert vertex_input is not None
    source_id = vertex_input.attrib["source"].lstrip("#")
    position_source = mesh.find(f"c:source[@id='{source_id}']", NS)
    assert position_source is not None
    position_array = position_source.find("c:float_array", NS)
    assert position_array is not None and position_array.text
    floats = [float(value) for value in position_array.text.split()]
    positions = list(zip(floats[0::3], floats[1::3], floats[2::3]))

    colors = {}
    for effect in root.findall(".//c:library_effects/c:effect", NS):
        diffuse = effect.find(".//c:lambert/c:diffuse/c:color", NS)
        assert diffuse is not None and diffuse.text
        colors[effect.attrib["id"].replace("-effect", "-material")] = [
            float(value) for value in diffuse.text.split()[:3]
        ]

    manifest = []
    for part_index, triangles in enumerate(mesh.findall("c:triangles", NS)):
        inputs = triangles.findall("c:input", NS)
        vertex_offset = next(int(item.attrib["offset"]) for item in inputs if item.attrib["semantic"] == "VERTEX")
        stride = max(int(item.attrib["offset"]) for item in inputs) + 1
        indices_element = triangles.find("c:p", NS)
        assert indices_element is not None and indices_element.text
        indices = [int(value) for value in indices_element.text.split()]
        count = int(triangles.attrib["count"])
        assert len(indices) == count * 3 * stride
        filename = f"{name}_{part_index}.stl"

        with (OUTPUT / filename).open("wb") as out:
            out.write(f"FANUC M-710iC/70 {name} material {part_index}".encode("ascii").ljust(80, b"\0"))
            out.write(struct.pack("<I", count))
            for triangle_index in range(count):
                points = []
                for corner in range(3):
                    index = indices[(triangle_index * 3 + corner) * stride + vertex_offset]
                    points.append(positions[index])
                a, b, c = points
                u = [b[i] - a[i] for i in range(3)]
                v = [c[i] - a[i] for i in range(3)]
                normal = (u[1] * v[2] - u[2] * v[1],
                          u[2] * v[0] - u[0] * v[2],
                          u[0] * v[1] - u[1] * v[0])
                length = math.sqrt(sum(value * value for value in normal))
                normal = tuple(value / length for value in normal) if length else (0, 0, 0)
                out.write(struct.pack("<12fH", *normal, *a, *b, *c, 0))

        material = triangles.attrib["material"]
        manifest.append({"link": name, "file": filename, "rgb": colors[material], "triangles": count})
    return manifest


def main() -> None:
    OUTPUT.mkdir(parents=True, exist_ok=True)
    parts = []
    for name in ("base", "j1", "j2", "j3", "j4", "j5", "j6"):
        parts.extend(convert(name))
    (OUTPUT / "manifest.json").write_text(json.dumps(parts, indent=2), encoding="utf-8")
    print(f"Wrote {len(parts)} visual parts, {sum(part['triangles'] for part in parts)} triangles")


if __name__ == "__main__":
    main()
