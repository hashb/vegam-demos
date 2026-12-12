"""Convert the source meshes to the GLB files in assets/.

    pip install trimesh pillow pycollada
    python scripts/convert_assets.py ycb <ycb dir> <out dir>     # <ycb dir>/<object>/google_16k/textured.obj
    python scripts/convert_assets.py ur5 <dae dir> <out dir>     # VAMP resources/ur5/meshes/ur5/visual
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


if __name__ == "__main__":
    {"ycb": ycb, "ur5": ur5}[sys.argv[1]](sys.argv[2], sys.argv[3])
