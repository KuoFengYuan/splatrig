# SPDX-License-Identifier: MIT
"""Texture a mesh from a dataset's photos, as one mesh with one texture image.

The texturing is done by texrecon from mvs-texturing, an external program found
through SPLATRIG_TEXRECON or PATH. It chooses a photo for every face and writes
the result as an OBJ with several texture pages. This module prepares its input
from a dataset folder, runs it, and packs the pages into a single image.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import time
from array import array
from pathlib import Path

from .session import read_json, read_jsonl, write_json

TEXRECON = "SPLATRIG_TEXRECON"
# texrecon leaves out of a photo the black pixels it reaches from the corners.
LINK = 2  # width of the black path that joins a masked region to the border, pixels


def texrecon_program(environ=None, which=shutil.which) -> str | None:
    return (os.environ if environ is None else environ).get(TEXRECON) or which("texrecon")


def cam_text(T_world_camera, size, params) -> str:
    """A texrecon .cam file: world-to-camera pose, then normalized intrinsics."""
    from .depthmaps import rotation_matrix
    camera_to_world = rotation_matrix(T_world_camera["quaternion_wxyz"])
    centre = T_world_camera["translation"]
    world_to_camera = [[camera_to_world[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(world_to_camera[i][j] * centre[j] for j in range(3)) for i in range(3)]
    (width, height), (fx, fy, cx, cy) = size, params
    values = [*t, *(v for row in world_to_camera for v in row)]
    return (" ".join(format(v, ".17g") for v in values) + "\n" +
            " ".join(format(v, ".17g") for v in (fx / max(width, height), 0.0, 0.0, fy / fx,
                                                  cx / width, cy / height)) + "\n")


def blacked_out(image, ignore):
    """The photo with ignored pixels black and joined to a black frame.

    Elsewhere nothing stays pure black, so the frame and what touches it are all
    that texrecon reaches from the corners.
    """
    import numpy as np
    from scipy import ndimage

    image = np.array(image, dtype=np.uint8)
    image[(image.sum(axis=2) == 0) & ~ignore] = 1
    height, width = ignore.shape
    black = ignore.copy()
    labels, count = ndimage.label(ignore)
    for label, (rows, columns) in enumerate(ndimage.find_objects(labels), 1):
        reach = (rows.start, height - rows.stop, columns.start, width - columns.stop)
        side = reach.index(min(reach))
        if not reach[side]:
            continue
        if side < 2:
            row = rows.start if side == 0 else rows.stop - 1
            x = int(np.flatnonzero(labels[row, columns] == label)[0]) + columns.start
            x = min(x, width - LINK)
            black[:row, x:x + LINK] |= side == 0
            black[row:, x:x + LINK] |= side == 1
        else:
            column = columns.start if side == 2 else columns.stop - 1
            y = int(np.flatnonzero(labels[rows, column] == label)[0]) + rows.start
            y = min(y, height - LINK)
            black[y:y + LINK, :column] |= side == 2
            black[y:y + LINK, column:] |= side == 3
    black[0], black[-1], black[:, 0], black[:, -1] = True, True, True, True
    image[black] = 0
    return image


def write_scene(dataset: Path, scene: Path, progress=None) -> dict:
    """A texrecon scene folder: every photo with its .cam file, masks painted black."""
    import numpy as np
    from PIL import Image
    from .depthmaps import read_cameras
    from .session import local_file

    cameras = read_cameras(dataset / "sparse/0/cameras.txt")
    records = list(read_jsonl(dataset / "image-poses.jsonl"))
    if not records:
        raise ValueError("The dataset has no photos")
    scene.mkdir()
    masked = 0
    for index, record in enumerate(records):
        source = local_file(dataset, record["image_path"])
        size, params = cameras[record["camera_id"]]
        name = Path(record["image_path"]).stem
        mask = dataset / "masks" / Path(record["image_path"]).name
        ignore = None
        if mask.is_file():
            with Image.open(mask) as picture:
                ignore = np.asarray(picture.convert("L")) < 128
            if ignore.shape != (size[1], size[0]):
                raise ValueError(f"{mask.name}: the mask is not the size of its photo")
        if ignore is not None and ignore.any():
            with Image.open(source) as picture:
                pixels = blacked_out(picture.convert("RGB"), ignore)
            Image.fromarray(pixels).save(scene / f"{name}.png", compress_level=1)
            masked += 1
        else:
            target = scene / f"{name}{source.suffix.lower()}"
            try:
                os.link(source, target)
            except OSError:
                shutil.copyfile(source, target)
        (scene / f"{name}.cam").write_text(cam_text(record["T_world_camera"], size, params),
                                           encoding="ascii")
        if progress and index % 100 == 0:
            progress(f"photos {index}/{len(records)}")
    return {"photos": len(records), "photos_with_masked_pixels": masked}


def write_mesh(source: Path, target: Path) -> dict:
    """The mesh as a binary PLY of single-precision vertices and triangles, which
    is what texrecon reads."""
    import numpy as np
    import open3d as o3d

    mesh = o3d.io.read_triangle_mesh(str(source))
    vertices = np.asarray(mesh.vertices, dtype="<f4")
    faces = np.asarray(mesh.triangles)
    if not len(vertices) or not len(faces):
        raise ValueError(f"{source.name} holds no triangles")
    records = np.empty(len(faces), dtype=[("n", "u1"), ("v", "<i4", 3)])
    records["n"], records["v"] = 3, faces
    with target.open("xb") as stream:
        stream.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(vertices)}\n"
                      "property float x\nproperty float y\nproperty float z\n"
                      f"element face {len(faces)}\nproperty list uchar int vertex_indices\n"
                      "end_header\n").encode("ascii"))
        stream.write(vertices.tobytes())
        stream.write(records.tobytes())
    return {"vertices": len(vertices), "triangles": len(faces)}


def read_materials(path: Path) -> dict:
    """material name -> texture file, from an MTL file."""
    pages, name = {}, None
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.split(None, 1)
        if len(parts) == 2 and parts[0] == "newmtl":
            name = parts[1].strip()
        elif len(parts) == 2 and parts[0] == "map_Kd" and name is not None:
            pages[name] = parts[1].strip()
    return pages


def shelves(sizes, width):
    """Positions for rectangles packed in rows of at most `width`, tallest first."""
    places, x, y, row = {}, 0, 0, 0
    for key in sorted(sizes, key=lambda k: (-sizes[k][1], -sizes[k][0], k)):
        w, h = sizes[key]
        if x and x + w > width:
            x, y, row = 0, y + row, 0
        places[key] = (x, y)
        x, row = x + w, max(row, h)
    return places, y + row


def pack(sizes, limit):
    """Place the pages in one image no larger than `limit` on a side.

    Returns each page's box (x, y, width, height) in the image, the image size and
    the scale that was applied to the pages.
    """
    widest = max(w for w, _ in sizes.values())
    area = sum(w * h for w, h in sizes.values())
    best = None
    # Rows from one page wide to all pages wide: keep the squarest layout.
    for width in sorted({widest, *(widest * n for n in range(2, len(sizes) + 1))}):
        places, height = shelves(sizes, width)
        used = max(x + sizes[k][0] for k, (x, _) in places.items())
        side = max(used, height)
        if best is None or side < best[0]:
            best = (side, places, used, height)
        if width * width >= 4 * area:
            break
    side, places, width, height = best
    scale = min(1.0, limit / side)
    boxes = {}
    for key, (x, y) in places.items():
        w, h = sizes[key]
        left, top = int(x * scale), int(y * scale)
        boxes[key] = (left, top, max(1, int((x + w) * scale) - left),
                      max(1, int((y + h) * scale) - top))
    return boxes, (max(1, int(width * scale)), max(1, int(height * scale))), scale


def merge_pages(obj: Path, output: Path, *, limit=16384, name="mesh", quality=95) -> dict:
    """Rewrite a textured OBJ with several texture pages as one OBJ with one image.

    Each page keeps its content and moves to its own box of the image, scaled by one
    common factor when the pages together exceed `limit` pixels on a side.
    """
    from PIL import Image

    Image.MAX_IMAGE_PIXELS = None  # our own pages and image, tens of megapixels each
    library = None
    with obj.open(encoding="utf-8") as stream:
        for line in stream:
            if line.startswith("mtllib "):
                library = obj.parent / line.split(None, 1)[1].strip()
                break
    if library is None:
        raise ValueError(f"{obj.name} names no material file")
    files = read_materials(library)
    if not files:
        raise ValueError(f"{library.name} holds no textured material")
    order = sorted(files)
    number = {material: index for index, material in enumerate(order)}
    sizes = {}
    for material in order:
        with Image.open(library.parent / files[material]) as page:
            sizes[material] = page.size
    boxes, (width, height), scale = pack(sizes, limit)

    # Which page each texture coordinate belongs to: the page of the faces that use it.
    owner, coordinates, current, faces = array("h"), 0, -1, 0
    with obj.open(encoding="utf-8") as stream:
        for line in stream:
            if line.startswith("vt "):
                coordinates += 1
            elif line.startswith("usemtl "):
                current = number.get(line.split(None, 1)[1].strip(), -1)
            elif line.startswith("f "):
                if len(owner) < coordinates:
                    owner.extend([-1] * (coordinates - len(owner)))
                faces += 1
                for corner in line.split()[1:]:
                    parts = corner.split("/")
                    if len(parts) > 1 and parts[1]:
                        index = int(parts[1])
                        index = index - 1 if index > 0 else coordinates + index
                        if current >= 0 and owner[index] not in (-1, current):
                            raise ValueError("A texture coordinate is used on two pages")
                        owner[index] = current
    owner.extend([-1] * (coordinates - len(owner)))

    moves = []
    for material in order:
        left, top, w, h = boxes[material]
        moves.append((left / width, w / width, 1 - (top + h) / height, h / height))
    seen, started = 0, False
    with obj.open(encoding="utf-8") as stream, \
            (output / f"{name}.obj").open("x", encoding="utf-8") as out:
        out.write(f"mtllib {name}.mtl\n")
        for line in stream:
            if line.startswith("vt "):
                page = owner[seen]
                seen += 1
                if page >= 0:
                    u, v = (float(value) for value in line.split()[1:3])
                    u0, du, v0, dv = moves[page]
                    line = f"vt {u0 + u * du:.7f} {v0 + v * dv:.7f}\n"
            elif line.startswith(("mtllib ", "usemtl ")):
                continue
            elif line.startswith("f ") and not started:
                out.write("usemtl scan\n")
                started = True
            out.write(line)
    (output / f"{name}.mtl").write_text(
        "newmtl scan\nKa 1.000000 1.000000 1.000000\nKd 1.000000 1.000000 1.000000\n"
        "Ks 0.000000 0.000000 0.000000\nd 1.000000\nillum 1\n"
        f"map_Kd {name}.jpg\n", encoding="utf-8")

    image = Image.new("RGB", (width, height))
    for material in order:
        left, top, w, h = boxes[material]
        with Image.open(library.parent / files[material]) as page:
            page = page.convert("RGB")
            if page.size != (w, h):
                page = page.resize((w, h), Image.LANCZOS)
            image.paste(page, (left, top))
    image.save(output / f"{name}.jpg", quality=quality, subsampling=0)
    return {"pages": len(order), "page_pixels": sum(w * h for w, h in sizes.values()),
            "image": [width, height], "page_scale": round(scale, 4),
            "texture_coordinates": coordinates, "faces": faces,
            "files": [f"{name}.obj", f"{name}.mtl", f"{name}.jpg"]}


def texture_mesh(dataset: Path, surface: Path, output: Path, *, texrecon=None, limit=16384,
                 threads=None, keep_pages=False, progress=None) -> dict:
    """Dataset photos and a mesh in the dataset's world -> mesh.obj, mesh.mtl and one
    mesh.jpg in the new folder `output`.

    `surface` is a mesh file or a build-surface folder. Faces no photo shows stay in
    the mesh, untextured. Masked pixels of the photos are not used.
    """
    from .export import new_output

    dataset, surface = dataset.resolve(), surface.resolve()
    if surface.is_dir():
        surface = surface / "surface.ply"
    if not surface.is_file():
        raise ValueError(f"No mesh at {surface}")
    if not (dataset / "sparse/0/cameras.txt").is_file() or \
            not (dataset / "image-poses.jsonl").is_file():
        raise ValueError("Expected a dataset/ folder from process-capture")
    if not 256 <= limit <= 65535:
        raise ValueError("The texture image is 256 to 65535 pixels on a side")
    program = texrecon or texrecon_program()
    if not program:
        raise ValueError("texrecon is unavailable; build mvs-texturing and set "
                         f"{TEXRECON} or put texrecon on PATH")
    source = read_json(dataset / "report.json") if (dataset / "report.json").is_file() else {}
    seconds, started = {}, time.monotonic()

    def step(name):
        nonlocal started
        now = time.monotonic()
        if seconds:
            last = next(reversed(seconds))
            seconds[last] = round(now - started, 1)
        if name:
            seconds[name], started = None, now
            if progress:
                progress(name)

    with new_output(output, dataset) as work:
        step("photos")
        scene = write_scene(dataset, work / "scene", progress)
        step("mesh")
        mesh = write_mesh(surface, work / "input.ply")
        step("texture")
        pages = work / "pages"
        pages.mkdir()
        command = [program, "--no_intermediate_results", "--keep_unseen_faces"]
        if threads:
            command.append(f"--num_threads={int(threads)}")
        command += [str(work / "scene"), str(work / "input.ply"), str(pages / "page")]
        with (work / "texrecon.log").open("xb") as log:
            try:
                code = subprocess.run(command, cwd=work, stdout=log,
                                      stderr=subprocess.STDOUT).returncode
            except OSError as error:
                raise ValueError(f"texrecon could not be started: {error}") from error
        if code or not (pages / "page.obj").is_file():
            raise ValueError(f"texrecon failed (exit {code}); see texrecon.log")
        step("merge")
        merged = merge_pages(pages / "page.obj", work, limit=limit)
        step(None)
        shutil.rmtree(work / "scene")
        (work / "input.ply").unlink()
        shutil.rmtree(pages / "tmp", ignore_errors=True)
        if not keep_pages:
            shutil.rmtree(pages)
        report = {"format": "splatrig-textured-mesh", "version": 1,
                  "dataset": str(dataset), "surface": str(surface), **scene, **mesh,
                  "texture": merged, "pages_kept": keep_pages,
                  "method": "mvs-texturing texrecon: one photo per face, seam levelling; "
                            "its texture pages packed into one image",
                  "provisional": source.get("provisional", True),
                  "synthetic": source.get("synthetic"),
                  "pose_revision": source.get("pose_revision"),
                  "limits": ["photo poses and exposure timing are as provisional as the "
                             "dataset's; colours can be offset from the geometry",
                             "faces no photo shows are left untextured"],
                  "seconds": seconds}
        write_json(work / "texture.json", report)
    return {**report, "output": str(output.resolve())}
