#!/usr/bin/env python3
"""Give the recovered SM_Forklift_* meshes a flat colour.

29 of the 30 .obj files in ../meshes carry no mtllib/usemtl/vt/vn at all, so
gz-common's OBJLoader (Fortress branch, tinyobjloader-based) assigns them no
material and ogre2 falls back to Default/White. The albedo/normal/ORM PNGs
next to them are UDIM-tiled and are reachable only through assimp's
unsubstituted <UDIM> placeholder (T_Forklift_B1_Albedo.%3CUDIM%3E.png), which
nothing in the stack expands, so no texture can be wired in. Flat Kd is the
mechanism that works end to end: OBJLoader maps Kd to SetDiffuse, and with no
map_Kd there is no lookup left that can fail silently.

This prepends two lines to the top of each material-less .obj:

    mtllib materials/forklift_flat.mtl
    usemtl <the material its visual already references in the xacro>

The part -> colour mapping is READ FROM urdf/forklift_b.xacro rather than
repeated here, so the xacro's <material> palette stays the single source of
truth for which part is which colour; only the RGB values live in
materials/forklift_flat.mtl, and test_forklift_xacro.py asserts the two agree.

Idempotent: any .obj that already names an mtllib is reported and skipped.
That is why SM_Forklift_Body_B01_01.obj is left alone -- it already resolves
its own materials/SM_Forklift_Body_B01_01.mtl, and its colour is set there.

Files are rewritten through a temp file and an atomic replace, byte for byte:
only the prepended ASCII header is new, and the original vertex/face text is
copied through untouched, so no float is ever reformatted.

Usage:
    python -I add_flat_materials_to_meshes.py [--apply]

Without --apply it is a dry run that reports what it would change.
"""

import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
XACRO = PACKAGE / "urdf" / "forklift_b.xacro"
MESHES = PACKAGE / "meshes"
FLAT_MTL = MESHES / "materials" / "forklift_flat.mtl"

PREFIX = "package://forklift_description/meshes/"
MTLLIB_LINE = "mtllib materials/forklift_flat.mtl\n"
SNIFF_BYTES = 4096


def visual_materials():
    """{obj filename: material name} for every mesh visual in the xacro."""
    wanted = {}
    for visual in ET.parse(XACRO).getroot().iter("visual"):
        mesh = visual.find(".//mesh")
        material = visual.find("material")
        if mesh is None or material is None:
            continue
        if material.find("color") is not None:
            continue  # an inline definition, not a palette reference
        filename = mesh.get("filename") or ""
        if filename.startswith(PREFIX):
            wanted[Path(filename).name] = material.get("name")
    return wanted


def flat_mtl_materials():
    """The newmtl names defined in forklift_flat.mtl."""
    names = []
    for line in FLAT_MTL.read_text(encoding="utf-8").splitlines():
        if line.startswith("newmtl "):
            names.append(line.split(None, 1)[1].strip())
    return names


def already_coloured(path):
    """The mtllib this .obj already declares, if any."""
    with open(path, "rb") as handle:
        head = handle.read(SNIFF_BYTES)
    for line in head.split(b"\n"):
        if line.startswith(b"mtllib "):
            return line[7:].decode("utf-8", "replace").strip()
    return None


def prepend(path, header):
    """Write header followed by the untouched original, atomically."""
    directory = path.parent
    with tempfile.NamedTemporaryFile(dir=directory, delete=False) as tmp:
        tmp_path = Path(tmp.name)
        try:
            tmp.write(header)
            with open(path, "rb") as src:
                shutil.copyfileobj(src, tmp, 1 << 20)
        except BaseException:
            tmp_path.unlink(missing_ok=True)
            raise
    tmp_path.replace(path)


def main():
    apply = "--apply" in sys.argv[1:]
    wanted = visual_materials()
    defined = set(flat_mtl_materials())

    on_disk = sorted(path.name for path in MESHES.glob("*.obj"))
    unknown = sorted(set(on_disk) - set(wanted))
    missing = sorted(set(wanted) - set(on_disk))
    if unknown:
        print(f"warning: on disk but not in the xacro: {unknown}")
    if missing:
        print(f"error: in the xacro but not on disk: {missing}")
        return 1

    changed, skipped = [], []
    for name in on_disk:
        path = MESHES / name
        material = wanted[name]
        existing = already_coloured(path)
        if existing is not None:
            skipped.append((name, existing))
            continue
        if material not in defined:
            print(f"error: {name} wants {material}, absent from {FLAT_MTL.name}")
            return 1
        header = f"{MTLLIB_LINE}usemtl {material}\n".encode("ascii")
        changed.append((name, material))
        if apply:
            prepend(path, header)

    verb = "prepended" if apply else "would prepend"
    for name, material in changed:
        print(f"{verb}: {name} -> usemtl {material}")
    for name, existing in skipped:
        print(f"left alone: {name} already declares mtllib {existing}")
    print(f"\n{len(changed)} to change, {len(skipped)} left alone"
          f"{'' if apply else ' (dry run; pass --apply to write)'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
