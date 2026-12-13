"""Convert the source meshes to the GLB files in assets/.

    pip install trimesh pillow pycollada scipy
    python scripts/convert_assets.py kr210l150 <dae dir> assets/kr210l150
    python scripts/convert_assets.py ycb <ycb dir> <out dir>     # <ycb dir>/<object>/google_16k/textured.obj
    python scripts/convert_assets.py ur5 <dae dir> <out dir>     # VAMP resources/ur5/meshes/ur5/visual
    python scripts/convert_assets.py m20ia <stl dir> assets/m20ia  # fanuc_m20ia_support/meshes/m20ia/visual
    npx gltfpack@1.3.0 -i <out>/<name>.glb -o assets/ycb/<name>.glb -si 0.12 -noq   # YCB: ~2k triangles
    npx gltfpack@1.3.0 -i <out>/<name>.glb -o assets/ur5/<name>.glb -si 0.5         # UR5

YCB objects: http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com/data/google/<object>_google_16k.tgz
"""

import os
import sys

import trimesh
from PIL import Image


def ycb(src, out):
    for name in sorted(os.listdir(src)):
        d = os.path.join(src, name, "google_16k")
        if not os.path.isdir(d):
            continue
        m = trimesh.load(os.path.join(d, "textured.obj"), force="mesh")
        m.visual.material.image = m.visual.material.image.convert("RGB").resize((512, 512), Image.LANCZOS)
        m.export(os.path.join(out, name + ".glb"))
        print(name, len(m.faces))


def ur5(src, out):
    for f in sorted(os.listdir(src)):
        if f.endswith(".dae"):
            trimesh.load(os.path.join(src, f)).export(os.path.join(out, f[:-4] + ".glb"))
            print(f)


def kr210l150(src, out):
    """Combine same-color DAE primitives and bake the URDF visual origins."""
    import math
    from collections import defaultdict

    for name in ["base_link"] + [f"link_{j}" for j in range(1, 7)]:
        dae = trimesh.load_scene(os.path.join(src, name + ".dae"))
        dae.apply_scale(0.0254)  # SketchUp files use inches
        if name not in ("link_1", "link_6"):
            dae.apply_transform(trimesh.transformations.rotation_matrix(-math.pi/2, [1, 0, 0]))
        colors = defaultdict(list)
        for part in dae.dump():
            rgba = tuple(part.visual.material.main_color)
            part.visual = trimesh.visual.ColorVisuals()
            colors[rgba].append(part)
        result = trimesh.Scene()
        for rgba, parts in colors.items():
            mesh = trimesh.util.concatenate(parts)
            mesh.merge_vertices(merge_norm=True)
            mesh.update_faces(mesh.unique_faces() & mesh.nondegenerate_faces())
            mesh.remove_unreferenced_vertices()
            if mesh.volume < 0:
                mesh.invert()
            mesh = trimesh.graph.smooth_shade(mesh, angle=math.radians(32), facet_minarea=None)
            # SketchUp diffuse colors are sRGB. glTF base color factors are linear.
            rgba = [float(c / 255) ** 2.2 for c in rgba]
            mat = trimesh.visual.material.PBRMaterial(
                baseColorFactor=rgba, doubleSided=True, metallicFactor=0.26, roughnessFactor=0.37)
            mesh.visual = trimesh.visual.TextureVisuals(material=mat)
            result.add_geometry(mesh)
        result.export(os.path.join(out, name + ".glb"), include_normals=True)
        print(name, result.bounds)


def m20ia(src, out):
    """FANUC M-20iA: the STL files have no color. FANUC yellow, a dark flange."""
    import math

    colors = {"link_6": (0.18, 0.18, 0.2)}
    for name in ["base_link"] + [f"link_{j}" for j in range(1, 7)]:
        mesh = trimesh.load(os.path.join(src, name + ".stl"))
        mesh.merge_vertices()
        mesh.update_faces(mesh.unique_faces() & mesh.nondegenerate_faces())
        mesh.remove_unreferenced_vertices()
        mesh = trimesh.graph.smooth_shade(mesh, angle=math.radians(30), facet_minarea=None)
        rgb = colors.get(name, (0.96, 0.77, 0.0))  # sRGB
        mat = trimesh.visual.material.PBRMaterial(
            baseColorFactor=[c ** 2.2 for c in rgb] + [1.0], doubleSided=True, metallicFactor=0.2,
            roughnessFactor=0.45)
        mesh.visual = trimesh.visual.TextureVisuals(material=mat)
        mesh.export(os.path.join(out, name + ".glb"), include_normals=True)
        print(name, len(mesh.faces))


if __name__ == "__main__":
    {"kr210l150": kr210l150, "ycb": ycb, "ur5": ur5, "m20ia": m20ia}[sys.argv[1]](sys.argv[2], sys.argv[3])
