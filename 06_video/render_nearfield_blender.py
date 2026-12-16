"""
Stage 6b (Project #4) — Photorealistic 10.0 s (240 frames, 1920x1080 @ 24 fps)
Blender 5.2 Cycles OptiX Film: 6G Upper-Midband FR3 (15.0 GHz) Radiating Near-Field
64x4 XL-MIMO 3D Spherical Beamfocusing Engine on Live AUP-ZU3 in Downtown Austin.

STRICT LOW-RAM / PURE NVIDIA RTX 4070 VRAM ARCHITECTURE:
  - Enables ONLY `OPTIX` on `NVIDIA GeForce RTX 4070 Laptop GPU` (`Intel Arc ONEAPI` & CPU disabled).
  - `sc.cycles.denoiser = "OPTIX"`, `use_persistent_data = False`, `tile_size = 2048`,
    `use_auto_tile = False`, `threads = 2`, `transparent_max_bounces = 24`.
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

HERE_EARLY = Path(__file__).resolve().parent
os.environ.setdefault("OPTIX_CACHE_PATH", str(HERE_EARLY / "renders" / "optix_cache"))
os.environ.setdefault("OMP_NUM_THREADS", "2")

import bmesh
import bpy
from mathutils import Vector
from mathutils.geometry import tessellate_polygon

HERE = Path(__file__).resolve().parent
DATA = json.loads((HERE / "video_data.json").read_text(encoding="utf-8"))

ARGS = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
STILL = int(ARGS[ARGS.index("--still") + 1]) if "--still" in ARGS else None
SAMPLES = int(ARGS[ARGS.index("--samples") + 1]) if "--samples" in ARGS else 16
FSTART = int(ARGS[ARGS.index("--fstart") + 1]) if "--fstart" in ARGS else 1
FEND = int(ARGS[ARGS.index("--fend") + 1]) if "--fend" in ARGS else 600

RENDERS = HERE / "renders"
RENDERS.mkdir(parents=True, exist_ok=True)
FPS, N_FRAMES = 24, 600  # Full 25.0-second unhurried 5-act 1080p film!
ACT2_COLLIDE = 97        # Act 1 (1..96, 4.0s): Macro 64x4 15GHz Panel + AUP-ZU3; Act 2 (97..204, 4.5s): 5G Far-Field Collision
ACT3_FOCUS   = 205       # Act 3 (205..360, 6.5s): 6G 3D Spherical Beamfocusing Macro & Side Dolly on UE1 sparing UE2
ACT4_TRACK   = 361       # Act 4 (361..492, 5.5s): Dynamic 40-Snapshot Collinear Plaza Sweep (UE1 + UE2 tracked at 0.38 us)
ACT5_AERIAL  = 493       # Act 5 (493..600, 4.5s): Unhurried Downtown Austin Congress Ave Canyon Summary Reveal


def set_interp(obj, mode: str = "BEZIER") -> None:
    if obj and obj.animation_data and obj.animation_data.action:
        fcs = getattr(obj.animation_data.action, "fcurves", None)
        if fcs:
            for fc in fcs:
                for kp in fc.keyframe_points:
                    kp.interpolation = mode


def principled_mat(name: str, color, rough: float = 0.5, metallic: float = 0.0, emit: float = 0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metallic
    if emit > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*color, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emit
    return m


def curtain_glass_mat():
    m = bpy.data.materials.new("AustinCurtainGlassNF")
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Roughness"].default_value = 0.07
    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
    add_xy = nt.nodes.new("ShaderNodeMath")
    add_xy.operation = "ADD"
    nt.links.new(sep.outputs["X"], add_xy.inputs[0])
    nt.links.new(sep.outputs["Y"], add_xy.inputs[1])
    comb = nt.nodes.new("ShaderNodeCombineXYZ")
    nt.links.new(add_xy.outputs[0], comb.inputs["X"])
    nt.links.new(sep.outputs["Z"], comb.inputs["Y"])
    brick = nt.nodes.new("ShaderNodeTexBrick")
    brick.offset = 0.0
    brick.inputs["Scale"].default_value = 1.0
    brick.inputs["Mortar Size"].default_value = 0.035
    brick.inputs["Mortar Smooth"].default_value = 0.01
    brick.inputs["Color1"].default_value = (0.05, 0.14, 0.24, 1.0)
    brick.inputs["Color2"].default_value = (0.09, 0.22, 0.34, 1.0)
    brick.inputs["Mortar"].default_value = (0.58, 0.56, 0.52, 1.0)
    brick.inputs["Brick Width"].default_value = 2.6
    brick.inputs["Row Height"].default_value = 3.6
    nt.links.new(comb.outputs["Vector"], brick.inputs["Vector"])
    nt.links.new(brick.outputs["Color"], bsdf.inputs["Base Color"])
    inv = nt.nodes.new("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.inputs[0].default_value = 1.0
    nt.links.new(brick.outputs["Fac"], inv.inputs[1])
    nt.links.new(inv.outputs[0], bsdf.inputs["Metallic"])
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return m


def emission_beam_mat(name: str, rgb, strength: float = 5.0, alpha: float = 0.28):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    mix = nt.nodes.new("ShaderNodeMixShader")
    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*rgb, 1.0)
    em.inputs["Strength"].default_value = strength
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.35
    mul = nt.nodes.new("ShaderNodeMath")
    mul.operation = "MULTIPLY"
    mul.inputs[0].default_value = alpha
    inv = nt.nodes.new("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.inputs[0].default_value = 1.0
    nt.links.new(lw.outputs["Facing"], inv.inputs[1])
    nt.links.new(inv.outputs[0], mul.inputs[1])
    nt.links.new(mul.outputs[0], mix.inputs["Fac"])
    nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
    nt.links.new(em.outputs["Emission"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
    return m


def setup_cycles_rtx4070_only():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    if hasattr(prefs, "refresh_devices"):
        prefs.refresh_devices()
    used_optix = False
    for d_ in prefs.devices:
        is_nv = (d_.type == "OPTIX" and "NVIDIA" in d_.name.upper())
        d_.use = is_nv
        if is_nv:
            used_optix = True
    if not used_optix:
        prefs.compute_device_type = "CUDA"
        if hasattr(prefs, "refresh_devices"):
            prefs.refresh_devices()
        for d_ in prefs.devices:
            d_.use = (d_.type == "CUDA" and "NVIDIA" in d_.name.upper())

    sc.cycles.device = "GPU"
    sc.cycles.samples = SAMPLES
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.adaptive_threshold = 0.055
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPTIX" if used_optix else "OPENIMAGEDENOISE"
    if hasattr(sc.cycles, "denoising_use_gpu"):
        sc.cycles.denoising_use_gpu = True

    sc.cycles.max_bounces = 2
    sc.cycles.diffuse_bounces = 1
    sc.cycles.glossy_bounces = 1
    sc.cycles.transparent_max_bounces = 24
    sc.cycles.caustics_reflective = False
    sc.cycles.caustics_refractive = False
    sc.cycles.use_auto_tile = False
    sc.cycles.tile_size = 2048

    sc.render.use_persistent_data = False
    sc.render.threads_mode = "FIXED"
    sc.render.threads = 2
    sc.render.resolution_x, sc.render.resolution_y = 1920, 1080
    sc.render.fps = FPS
    sc.frame_start, sc.frame_end = FSTART, FEND

    sc.view_settings.view_transform = "AgX"
    try:
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    sc.view_settings.exposure = -0.80

    world = bpy.data.worlds.new("AustinNFSky")
    sc.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    sky = world.node_tree.nodes.new("ShaderNodeTexSky")
    for st_ in ("MULTIPLE_SCATTERING", "NISHITA", "SINGLE_SCATTERING"):
        try:
            sky.sky_type = st_
            break
        except Exception:
            continue
    try:
        sky.sun_elevation = math.radians(22.0)
        sky.sun_rotation = math.radians(215.0)
    except Exception:
        pass
    world.node_tree.links.new(sky.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.38

    sun = bpy.data.objects.new("SunKey", bpy.data.lights.new("SunKey", "SUN"))
    sun.data.energy = 2.8
    sun.data.angle = math.radians(0.85)
    sun.data.color = (1.0, 0.85, 0.66)
    sun.rotation_euler = (math.radians(68.0), 0.0, math.radians(42.0))
    sc.collection.objects.link(sun)

    fill = bpy.data.objects.new("SkyFill", bpy.data.lights.new("SkyFill", "SUN"))
    fill.data.energy = 0.32
    fill.data.color = (0.62, 0.80, 1.0)
    fill.rotation_euler = (math.radians(50.0), 0.0, math.radians(-135.0))
    sc.collection.objects.link(fill)
    return sc


def build_austin_city(sc):
    bpy.ops.mesh.primitive_plane_add(size=24000.0, location=(20.0, 60.0, 0.0))
    gnd = bpy.context.active_object
    gnd.data.materials.append(principled_mat("UrbanGround", (0.09, 0.10, 0.115), rough=0.86))

    bm_road = bmesh.new()
    bm_mark = bmesh.new()
    for pts in DATA["streets"]:
        for i in range(len(pts) - 1):
            p0 = Vector((pts[i][0], pts[i][1], 0.03))
            p1 = Vector((pts[i + 1][0], pts[i + 1][1], 0.03))
            dv = p1 - p0
            L = dv.length
            if L < 1.0:
                continue
            tang = dv / L
            perp = Vector((-tang.y, tang.x, 0.0)) * 7.2
            v0 = bm_road.verts.new(p0 - perp)
            v1 = bm_road.verts.new(p0 + perp)
            v2 = bm_road.verts.new(p1 + perp)
            v3 = bm_road.verts.new(p1 - perp)
            try:
                bm_road.faces.new((v0, v1, v2, v3))
            except ValueError:
                pass
            n_d = int(L // 6.0)
            p_m = Vector((-tang.y, tang.x, 0.0)) * 0.14
            for k in range(n_d):
                a0 = p0 + tang * (k * 6.0 + 1.0) + Vector((0, 0, 0.015))
                a1 = p0 + tang * (k * 6.0 + 3.6) + Vector((0, 0, 0.015))
                m0 = bm_mark.verts.new(a0 - p_m)
                m1 = bm_mark.verts.new(a0 + p_m)
                m2 = bm_mark.verts.new(a1 + p_m)
                m3 = bm_mark.verts.new(a1 - p_m)
                try:
                    bm_mark.faces.new((m0, m1, m2, m3))
                except ValueError:
                    pass

    for nm, bm, mat in [
        ("RoadSurface", bm_road, principled_mat("RoadwayMat", (0.055, 0.06, 0.07), rough=0.76)),
        ("LaneMarks", bm_mark, principled_mat("LaneYellow", (0.85, 0.68, 0.18), rough=0.5, emit=0.3)),
    ]:
        me = bpy.data.meshes.new(nm)
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new(nm, me)
        ob.data.materials.append(mat)
        sc.collection.objects.link(ob)

    bm_glass = bmesh.new()
    bm_conc = bmesh.new()
    for b in DATA["buildings"]:
        pts2d = [Vector((p[0], p[1])) for p in b["pts"]]
        h = float(b["h"])
        bm = bm_glass if b["is_glass"] else bm_conc
        tris = tessellate_polygon([pts2d])
        bot_v = [bm.verts.new((p.x, p.y, 0.0)) for p in pts2d]
        top_v = [bm.verts.new((p.x, p.y, h)) for p in pts2d]
        n_v = len(pts2d)
        for i in range(n_v):
            j = (i + 1) % n_v
            try:
                bm.faces.new((bot_v[i], bot_v[j], top_v[j], top_v[i]))
            except ValueError:
                pass
        for t0, t1, t2 in tris:
            if t0 < n_v and t1 < n_v and t2 < n_v and len({t0, t1, t2}) == 3:
                try:
                    bm.faces.new((top_v[t0], top_v[t1], top_v[t2]))
                except ValueError:
                    pass

    for name, bm, mat in [
        ("AustinGlassTowers", bm_glass, curtain_glass_mat()),
        ("AustinStoneBuildings", bm_conc, principled_mat("AustinLimestone", (0.42, 0.40, 0.37), rough=0.68)),
    ]:
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        me = bpy.data.meshes.new(name + "Mesh")
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new(name, me)
        ob.data.materials.append(mat)
        sc.collection.objects.link(ob)


def build_xlmimo_panel(sc, bs_c: Vector, u_bore: Vector, u_arr: Vector):
    """Build wide 64x4 (256-patch) 15 GHz Rogers RO4350B XL-MIMO panel + AUP-ZU3 enclosure."""
    yaw = math.atan2(u_bore.y, u_bore.x)
    root = bpy.data.objects.new("XLMIMO_64x4_Root", None)
    root.location = bs_c
    root.rotation_euler = (0.0, 0.0, yaw)
    sc.collection.objects.link(root)

    # Support gantry mast
    bpy.ops.mesh.primitive_cylinder_add(radius=0.14, depth=bs_c.z, location=(-0.15, 0.0, -bs_c.z / 2.0))
    pole = bpy.context.active_object
    pole.parent = root
    pole.data.materials.append(principled_mat("GantrySteel", (0.20, 0.23, 0.26), rough=0.35, metallic=0.85))

    # True-scale 3.024 m wide (64 x 48 mm modular 4-patch HFSS sub-array tiles = 256 gold patches) x 0.42 m tall ribbon
    pw_y, ph_z = 3.024, 0.42
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.0))
    frame = bpy.context.active_object
    frame.parent = root
    frame.scale = (0.10, pw_y + 0.12, ph_z + 0.10)
    frame.data.materials.append(principled_mat("AlumFrame", (0.14, 0.16, 0.19), rough=0.32, metallic=0.85))

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.04, 0.0, 0.0))
    sub = bpy.context.active_object
    sub.parent = root
    sub.scale = (0.04, pw_y, ph_z)
    sub.data.materials.append(principled_mat("RO4350B_15G_Sub", (0.82, 0.80, 0.73), rough=0.45))

    # Single merged BMesh of 64x4 = 256 gold-plated 15 GHz copper microstrip patches!
    bm_cu = bmesh.new()
    dy = pw_y / 64.0
    dz = ph_z / 4.0
    for c in range(64):
        yc = (c - 31.5) * dy
        for r in range(4):
            zc = (r - 1.5) * dz
            v0 = bm_cu.verts.new((0.065, yc - dy * 0.34, zc - dz * 0.32))
            v1 = bm_cu.verts.new((0.065, yc + dy * 0.34, zc - dz * 0.32))
            v2 = bm_cu.verts.new((0.065, yc + dy * 0.34, zc + dz * 0.32))
            v3 = bm_cu.verts.new((0.065, yc - dy * 0.34, zc + dz * 0.32))
            bm_cu.faces.new((v0, v1, v2, v3))
    me_cu = bpy.data.meshes.new("Patches256Mesh")
    bm_cu.to_mesh(me_cu)
    bm_cu.free()
    ob_cu = bpy.data.objects.new("Patches256", me_cu)
    ob_cu.parent = root
    ob_cu.data.materials.append(principled_mat("CopperGold15G", (0.92, 0.58, 0.24), rough=0.20, metallic=0.96))
    sc.collection.objects.link(ob_cu)

    # AUP-ZU3 FPGA Controller Enclosure + 4 Bank-65 Status LEDs
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-0.12, -pw_y * 0.62, 0.0))
    zu3 = bpy.context.active_object
    zu3.parent = root
    zu3.scale = (0.22, 0.34, 0.32)
    zu3.data.materials.append(principled_mat("ZU3_Case", (0.07, 0.09, 0.12), rough=0.35, metallic=0.8))
    for li in range(4):
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=1, radius=0.018, location=(0.0, -pw_y * 0.62 - 0.09 + li * 0.06, 0.08))
        led = bpy.context.active_object
        led.parent = root
        led.data.materials.append(principled_mat(f"LED_{li}", (0.15, 0.96, 0.65), rough=0.2, emit=6.0))


def build_ue1_pedestrian_and_ue2_shuttle(sc):
    # UE1: Near-Field Pedestrian / AR Visor Terminal (at r1 ~ 9..13 m)
    ue1 = bpy.data.objects.new("UE1_Near_AR_User", None)
    sc.collection.objects.link(ue1)
    bpy.ops.mesh.primitive_cylinder_add(radius=0.28, depth=1.35, location=(0.0, 0.0, 0.72))
    torso = bpy.context.active_object
    bpy.ops.object.shade_smooth()
    torso.parent = ue1
    torso.data.materials.append(principled_mat("PedJacket", (0.16, 0.22, 0.32), rough=0.55))
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.20, location=(0.0, 0.0, 1.58))
    head = bpy.context.active_object
    bpy.ops.object.shade_smooth()
    head.parent = ue1
    head.data.materials.append(principled_mat("PedHelmet", (0.85, 0.87, 0.90), rough=0.25))
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 1.62))
    visor = bpy.context.active_object
    visor.parent = ue1
    visor.scale = (0.32, 0.36, 0.12)
    visor.data.materials.append(principled_mat("AR_15G_Visor", (0.10, 0.96, 0.75), rough=0.15, emit=5.0))

    # UE2: Mid-Range Autonomous Shuttle (collinear at exact same azimuth, r2 ~ 27..37 m!)
    ue2 = bpy.data.objects.new("UE2_MidRange_Shuttle", None)
    sc.collection.objects.link(ue2)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.85))
    body = bpy.context.active_object
    body.parent = ue2
    body.scale = (4.6, 2.05, 1.15)
    body.data.materials.append(principled_mat("ShuttleBody", (0.88, 0.62, 0.14), rough=0.24, metallic=0.75))
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.26, location=(0.0, 0.0, 1.58))
    radome = bpy.context.active_object
    bpy.ops.object.shade_smooth()
    radome.parent = ue2
    radome.scale = (1.3, 0.9, 0.5)
    radome.data.materials.append(principled_mat("UE2_15G_Dome", (1.0, 0.78, 0.18), rough=0.2, emit=5.0))
    return ue1, ue2


def create_cone_or_spot(name: str, mat, is_ellipsoid: bool = False, r1: float = 0.75, r2: float = 0.14):
    if is_ellipsoid:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=36, ring_count=20, radius=1.0, location=(0.0, 0.0, 0.0))
    else:
        bpy.ops.mesh.primitive_cone_add(vertices=40, radius1=r1, radius2=r2, depth=1.0, location=(0.0, 0.0, 0.5))
    ob = bpy.context.active_object
    ob.name = name
    bpy.ops.object.shade_smooth()
    if not is_ellipsoid:
        bpy.ops.object.transform_apply(location=True, rotation=False, scale=False)
    ob.visible_shadow = False
    ob.data.materials.append(mat)
    return ob


def aim_cone(ob, p_start: Vector, p_end: Vector, frame: int) -> None:
    dv = p_end - p_start
    dist = max(dv.length, 0.05)
    ob.location = p_start
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = dv.normalized().to_track_quat("Z", "Y")
    ob.scale = (1.0, 1.0, dist)
    ob.keyframe_insert(data_path="location", frame=frame)
    ob.keyframe_insert(data_path="rotation_quaternion", frame=frame)
    ob.keyframe_insert(data_path="scale", frame=frame)


def place_focal_ellipsoid(ob, p_focus: Vector, dir_ray: Vector, dof_m: float, width_m: float, frame: int) -> None:
    ob.location = p_focus
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = dir_ray.normalized().to_track_quat("Z", "Y")
    ob.scale = (width_m, width_m, dof_m)
    ob.keyframe_insert(data_path="location", frame=frame)
    ob.keyframe_insert(data_path="rotation_quaternion", frame=frame)
    ob.keyframe_insert(data_path="scale", frame=frame)


def main() -> None:
    sc = setup_cycles_rtx4070_only()
    build_austin_city(sc)

    bs_c = Vector(DATA["bs_center"])
    u_bore = Vector(DATA["u_bore"]).normalized()
    u_arr = Vector(DATA["u_arr"]).normalized()
    ue1_pts = [Vector(p) for p in DATA["ue1_pos"]]
    ue2_pts = [Vector(p) for p in DATA["ue2_pos"]]

    build_xlmimo_panel(sc, bs_c, u_bore, u_arr)
    ue1, ue2 = build_ue1_pedestrian_and_ue2_shuttle(sc)

    # Act 2 ONLY (97..204): 5G Far-Field Planar Collision Stripe (Crimson beam hitting BOTH collinear users!)
    # Hidden during Act 1 (1..96) so the 256 gold-plated 15 GHz RO4350B patches & AUP-ZU3 shine unobstructed!
    ff_stripe = create_cone_or_spot(
        "FarField_Collision_Stripe",
        emission_beam_mat("FF_Crimson", (1.0, 0.16, 0.22), strength=5.2, alpha=0.28),
        is_ellipsoid=False, r1=1.25, r2=1.45,
    )
    ff_stripe.hide_render = True
    ff_stripe.keyframe_insert(data_path="hide_render", frame=1)
    ff_stripe.hide_render = False
    ff_stripe.keyframe_insert(data_path="hide_render", frame=ACT2_COLLIDE)
    ff_stripe.hide_render = True
    ff_stripe.keyframe_insert(data_path="hide_render", frame=ACT3_FOCUS)

    # Act 3-5 (205..600): 6G Converging Spherical Near-Field Cones (wide 0.75 m aperture -> tight focal waist!)
    # + Glowing Finite-Depth 3D Ellipsoidal Focal Spots at r1 (UE1) and r2 (UE2)!
    nf_cone1 = create_cone_or_spot("NF_Converging_UE1", emission_beam_mat("NF1_Cone", (0.08, 0.95, 0.72), strength=3.6, alpha=0.17), r1=1.42, r2=0.15)
    nf_spot1 = create_cone_or_spot("NF_3DFocalSpot_UE1", emission_beam_mat("NF1_Spot", (0.12, 1.0, 0.78), strength=9.0, alpha=0.45), is_ellipsoid=True)

    nf_cone2 = create_cone_or_spot("NF_Converging_UE2", emission_beam_mat("NF2_Cone", (1.0, 0.74, 0.14), strength=3.2, alpha=0.13), r1=1.42, r2=0.24)
    nf_spot2 = create_cone_or_spot("NF_3DFocalSpot_UE2", emission_beam_mat("NF2_Spot", (1.0, 0.80, 0.18), strength=8.5, alpha=0.42), is_ellipsoid=True)

    for ob in (nf_cone1, nf_spot1, nf_cone2, nf_spot2):
        ob.hide_render = True
        ob.keyframe_insert(data_path="hide_render", frame=1)
        ob.hide_render = False
        ob.keyframe_insert(data_path="hide_render", frame=ACT3_FOCUS)

    ap_origin = bs_c + u_bore * 0.08
    yaw_road = math.atan2(u_bore.y, u_bore.x)

    for f in range(1, N_FRAMES + 1, 2):
        if f < ACT3_FOCUS:
            # Slow gentle drift around broadside collinear alignment (s = 8..12) during Acts 1-2 (5G Far-Field Collision)
            s_f = 8.0 + 4.0 * ((f - 1) / float(ACT3_FOCUS - 1))
        else:
            # Smooth unhurried 16.5-second sweep across all 40 Downtown Austin Congress Ave snapshots!
            s_f = ((f - ACT3_FOCUS) / float(N_FRAMES - ACT3_FOCUS)) * 39.0
        i0 = int(math.floor(min(max(s_f, 0.0), 38.0)))
        fr = min(max(s_f - i0, 0.0), 1.0)

        p1 = ue1_pts[i0].lerp(ue1_pts[i0 + 1], fr)
        p2 = ue2_pts[i0].lerp(ue2_pts[i0 + 1], fr)

        ue1.location = (p1.x, p1.y, 0.02)
        ue1.rotation_euler = (0.0, 0.0, yaw_road + math.pi)
        ue1.keyframe_insert(data_path="location", frame=f)
        ue1.keyframe_insert(data_path="rotation_euler", frame=f)

        ue2.location = (p2.x, p2.y, 0.02)
        ue2.rotation_euler = (0.0, 0.0, yaw_road + math.pi)
        ue2.keyframe_insert(data_path="location", frame=f)
        ue2.keyframe_insert(data_path="rotation_euler", frame=f)

        d_ray = (p2 - ap_origin).normalized()
        aim_cone(ff_stripe, ap_origin, p2 + d_ray * 8.0, f)

        p1_head = Vector((p1.x, p1.y, 1.62))
        p2_head = Vector((p2.x, p2.y, 1.62))
        aim_cone(nf_cone1, ap_origin, p1_head, f)
        place_focal_ellipsoid(nf_spot1, p1_head, p1_head - ap_origin, dof_m=1.45, width_m=0.42, frame=f)

        aim_cone(nf_cone2, ap_origin, p2_head, f)
        place_focal_ellipsoid(nf_spot2, p2_head, p2_head - ap_origin, dof_m=3.10, width_m=0.68, frame=f)

    # 5-Act Collision-Free Super-35 Cinema Camera Choreography along Congress Avenue Plaza
    cam_data = bpy.data.cameras.new("NF_CinemaCam")
    cam_data.lens = 24.0
    cam_data.clip_end = 4000.0
    cam = bpy.data.objects.new("NF_CinemaCam", cam_data)
    sc.collection.objects.link(cam)
    sc.camera = cam

    tgt = bpy.data.objects.new("NF_CamTarget", None)
    sc.collection.objects.link(tgt)
    trk = cam.constraints.new(type="TRACK_TO")
    trk.target = tgt
    trk.track_axis = "TRACK_NEGATIVE_Z"
    trk.up_axis = "UP_Y"

    cam_keys = [
        # Act 1 (1..96, 4.0 s): Unobstructed macro hero shot of 3.024 m (256-patch) 15 GHz RO4350B Ribbon + 4-LED AUP-ZU3
        (1,   bs_c + u_bore * 3.8 + u_arr * 1.1 + Vector((0, 0, 0.25)), bs_c + u_arr * 0.25 + Vector((0, 0, -0.05))),
        (88,  bs_c + u_bore * 4.4 - u_arr * 1.4 + Vector((0, 0, 0.55)), bs_c + u_arr * 0.15 + Vector((0, 0, -0.05))),
        # Act 2 (97..204, 4.5 s): Elevated 3/4 street angle framing BOTH collinear UE1 (~10 m) & UE2 (~33 m) inside 5G crimson collision!
        (118, bs_c - u_bore * 3.5 + u_arr * 6.8 + Vector((0, 0, 5.2)),  bs_c + u_bore * 18.0 - Vector((0, 0, 2.2))),
        (198, bs_c + u_bore * 3.0 + u_arr * 8.2 + Vector((0, 0, 6.8)),  bs_c + u_bore * 20.0 - Vector((0, 0, 2.4))),
        # Act 3 (205..360, 6.5 s): 6G 3D Spherical Beamfocusing ignites! Lateral perspective framing BOTH cyan UE1 spot & golden UE2 spot
        (232, bs_c + u_bore * 6.0  - u_arr * 8.5 + Vector((0, 0, 6.2)), bs_c + u_bore * 18.5 - Vector((0, 0, 2.5))),
        (352, bs_c + u_bore * 16.0 - u_arr * 9.0 + Vector((0, 0, 7.4)), bs_c + u_bore * 21.5 - Vector((0, 0, 2.5))),
        # Act 4 (361..492, 5.5 s): Dynamic tracking sweep along Congress Ave watching UE1 & UE2 multiplexed at 0.388 us latency
        (395, bs_c + u_bore * 22.0 + u_arr * 8.6 + Vector((0, 0, 7.6)), bs_c + u_bore * 22.0 - Vector((0, 0, 2.5))),
        (485, bs_c + u_bore * 36.0 + u_arr * 7.8 + Vector((0, 0, 8.5)), bs_c + u_bore * 18.0 - Vector((0, 0, 2.4))),
        # Act 5 (493..600, 4.5 s): Cinematic helicopter 38-deg hero angle over Downtown Austin Congress Ave Canyon
        (528, bs_c - u_bore * 18.0 + u_arr * 9.5 + Vector((0, 0, 34.0)), bs_c + u_bore * 21.0 - Vector((0, 0, 1.5))),
        (600, bs_c - u_bore * 22.0 - u_arr * 8.5 + Vector((0, 0, 42.0)), bs_c + u_bore * 22.0 - Vector((0, 0, 1.5))),
    ]
    for fk, cp, tp in cam_keys:
        cam.location = cp
        tgt.location = tp
        cam.keyframe_insert(data_path="location", frame=fk)
        tgt.keyframe_insert(data_path="location", frame=fk)

    set_interp(cam, "BEZIER")
    set_interp(tgt, "BEZIER")

    if STILL is not None:
        sc.frame_set(STILL)
        sc.render.filepath = str(RENDERS / f"still_{STILL:04d}.png")
        bpy.ops.render.render(write_still=True)
    else:
        for f in range(FSTART, FEND + 1):
            sc.frame_set(f)
            sc.render.filepath = str(RENDERS / f"frame_{f:04d}.png")
            bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
