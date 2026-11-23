"""Export Menagerie visual meshes in their compiled body frames for the browser.

The viewer animates these nodes with MuJoCo body poses. Only visual triangles
are simplified. Collision shapes and inertias stay in the physics models.
"""

import json
import struct
from pathlib import Path

import mujoco
import mujoco_menagerie as mm
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "site/public/experiments/control/data"


def simplify(vertices, faces):
    # Merge nearby vertices at 3 mm resolution for projector-sized meshes.
    _, groups = np.unique(
        np.rint(vertices / 0.003).astype(int), axis=0, return_inverse=True
    )
    merged = np.column_stack([np.bincount(groups, weights=v) for v in vertices.T])
    merged /= np.bincount(groups)[:, None]
    faces = groups[faces]
    faces = faces[
        (faces[:, 0] != faces[:, 1])
        & (faces[:, 1] != faces[:, 2])
        & (faces[:, 2] != faces[:, 0])
    ]
    return merged, faces


def export(model, name, texture=None):
    doc = {
        "asset": {"version": "2.0", "generator": "FORC Menagerie visual export"},
        "scene": 0,
        "scenes": [{"nodes": []}],
        "nodes": [],
        "meshes": [],
        "materials": [],
        "accessors": [],
        "bufferViews": [],
    }
    buffer = bytearray()

    def view(content):
        buffer.extend(bytes((-len(buffer)) % 4))
        i = len(doc["bufferViews"])
        doc["bufferViews"].append(
            {"buffer": 0, "byteOffset": len(buffer), "byteLength": len(content)}
        )
        buffer.extend(content)
        return i

    def accessor(array, indices=False):
        array = np.asarray(array, dtype="<u4" if indices else "<f4")
        record = {
            "bufferView": view(array.tobytes()),
            "componentType": 5125 if indices else 5126,
            "count": len(array),
            "type": "SCALAR" if indices else f"VEC{array.shape[1]}",
        }
        if not indices and array.shape[1] == 3:
            record.update(
                min=array.min(axis=0).tolist(), max=array.max(axis=0).tolist()
            )
        doc["accessors"].append(record)
        return len(doc["accessors"]) - 1

    if texture:
        doc["images"] = [
            {"bufferView": view(texture.read_bytes()), "mimeType": "image/png"}
        ]
        doc["textures"] = [{"source": 0}]
    bodies, meshes = {}, {}
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_group[g] == 3:
            continue
        body = int(model.geom_bodyid[g])
        if body not in bodies:
            bodies[body] = len(doc["nodes"])
            doc["scenes"][0]["nodes"].append(bodies[body])
            doc["nodes"].append(
                {
                    "name": model.body(body).name,
                    "extras": {"bodyId": body},
                    "children": [],
                }
            )
        mesh, material = int(model.geom_dataid[g]), int(model.geom_matid[g])
        color = model.mat_rgba[material] if material >= 0 else model.geom_rgba[g]
        key = (mesh, tuple(color))
        if key not in meshes:
            start = model.mesh_vertadr[mesh]
            verts = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
            start = model.mesh_faceadr[mesh]
            faces = model.mesh_face[start : start + model.mesh_facenum[mesh]]
            attrs = {}
            if texture:
                # MuJoCo has already converted OBJ's bottom-origin texture V to
                # the top-origin convention used by glTF with the original PNG.
                corners = slice(start, start + len(faces))
                texcoords = model.mesh_texcoordadr[mesh] + model.mesh_facetexcoord[corners]
                normals = model.mesh_normaladr[mesh] + model.mesh_facenormal[corners]
                attrs["TEXCOORD_0"] = accessor(model.mesh_texcoord[texcoords].reshape(-1, 2))
                attrs["NORMAL"] = accessor(model.mesh_normal[normals].reshape(-1, 3))
                verts = verts[faces].reshape(-1, 3)
                faces = np.arange(len(verts)).reshape(-1, 3)
            else:
                verts, faces = simplify(verts, faces)
            attrs["POSITION"] = accessor(verts)
            pbr = {
                "metallicFactor": 0.08,
                "roughnessFactor": 0.72,
                "baseColorFactor": color.tolist(),
            }
            if texture:
                pbr["baseColorTexture"] = {"index": 0}
            primitive = {
                "attributes": attrs,
                "indices": accessor(faces.ravel(), True),
                "material": len(doc["materials"]),
            }
            doc["materials"].append({"pbrMetallicRoughness": pbr, "doubleSided": True})
            meshes[key] = len(doc["meshes"])
            doc["meshes"].append({"primitives": [primitive]})
        doc["nodes"][bodies[body]]["children"].append(len(doc["nodes"]))
        doc["nodes"].append(
            {
                "mesh": meshes[key],
                "translation": model.geom_pos[g].tolist(),
                "rotation": np.roll(model.geom_quat[g], -1).tolist(),
            }
        )
    doc["buffers"] = [{"byteLength": len(buffer)}]
    raw = json.dumps(doc, separators=(",", ":")).encode()
    raw += b" " * ((-len(raw)) % 4)
    buffer.extend(bytes((-len(buffer)) % 4))
    chunks = (
        struct.pack("<I4s", len(raw), b"JSON")
        + raw
        + struct.pack("<I4s", len(buffer), b"BIN\0")
        + buffer
    )
    (DEST / (name + ".glb")).write_bytes(
        struct.pack("<4sII", b"glTF", 2, 12 + len(chunks)) + chunks
    )


if __name__ == "__main__":
    drone = mm.get("skydio_x2")
    export(drone.model(), "x2", next((drone.path() / "assets").glob("*.png")))
    export(mm.load("unitree_go2"), "go2")
    export(mm.load("unitree_g1"), "g1-balance")
    flip = mujoco.MjSpec.from_file(
        str(ROOT / "practices/legged/assets/g1.xml"),
        assets=mm.get("unitree_g1").assets(),
    )
    export(flip.compile(), "g1-flip")
