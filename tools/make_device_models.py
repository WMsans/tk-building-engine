"""Builds the demo's Zonai device models (our own shapes, not TotK's) and exports one .glb per device.

    blender -b --factory-startup --python tools/make_device_models.py

Every number below is in Godot's axes (-Z forward, +Y up, metres); `g()` converts to Blender's. A model fits
the 0.8 m cube its device's collision box fills (the balloon excepted), and its shape points the way its
script works: fan, rocket, cannon and flame emitter along -Z, spring up, steering stick's front -Z.
Objects named `Marking*` get the emissive `Marking` material, which device_glow.gd lights while the device is
on; exactly one object per model is `Front`, the piece that shows the working side (tests/test_device_models.gd).
Tune a shape by changing its numbers and rerunning; the outputs are plain .glb files Blender can open too.
"""
import math
import os

import bpy

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "demo", "devices", "models")
BODY = ((0.62, 0.58, 0.5, 1.0), 0.8, None)
MARK = ((0.2, 1.0, 0.8, 1.0), 0.4, ((0.2, 1.0, 0.8, 1.0), 1.0))
# Blender primitives run along Blender Z (= Godot +Y); these turn that onto a Godot axis, keeping the
# primitive's "bottom" on the axis' negative side.
ROT = {"y": (0.0, 0.0, 0.0), "z": (math.pi / 2, 0.0, 0.0), "x": (0.0, math.pi / 2, 0.0)}


def g(v):
    return (v[0], -v[2], v[1])


_mats = {}


def mat(spec, name):
    if name not in _mats:
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        p = m.node_tree.nodes["Principled BSDF"]
        p.inputs["Base Color"].default_value = spec[0]
        p.inputs["Roughness"].default_value = spec[1]
        if spec[2]:
            p.inputs["Emission Color"].default_value = spec[2][0]
            p.inputs["Emission Strength"].default_value = spec[2][1]
        _mats[name] = m
    return _mats[name]


def done(name, rot=(0.0, 0.0, 0.0), tilt_x=0.0):
    o = bpy.context.active_object
    o.name = name
    o.data.name = name
    o.rotation_euler = (rot[0] + tilt_x, rot[1], rot[2])
    m = mat(MARK, "Marking") if name.startswith("Marking") else mat(BODY, "Body")
    o.data.materials.append(m)
    bpy.ops.object.shade_smooth() if "Box" not in name and name not in _flat else None
    return o


_flat = set()


def box(name, size, at, rot_z=0.0):
    """size and at in Godot axes; rot_z turns it about Godot Z (Blender -Y)."""
    _flat.add(name)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=g(at))
    o = bpy.context.active_object
    o.scale = (size[0], size[2], size[1])
    done(name, (0.0, -rot_z, 0.0))


def cyl(name, r, depth, at, axis="y", tilt_x=0.0, verts=32):
    bpy.ops.mesh.primitive_cylinder_add(vertices=verts, radius=r, depth=depth, location=g(at))
    done(name, ROT[axis], tilt_x)


def cone(name, r_neg, r_pos, depth, at, axis="y"):
    """r_neg: radius at the negative end of the Godot axis, r_pos at the positive end."""
    bpy.ops.mesh.primitive_cone_add(vertices=32, radius1=r_neg, radius2=r_pos, depth=depth, location=g(at))
    done(name, ROT[axis])


def torus(name, major, minor, at, axis="y"):
    bpy.ops.mesh.primitive_torus_add(major_radius=major, minor_radius=minor, location=g(at),
                                     major_segments=48, minor_segments=12)
    done(name, ROT[axis])


def sphere(name, r, at):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=r, location=g(at), segments=32, ring_count=16)
    done(name)


# --- devices ---------------------------------------------------------------------------------------------

def fan():
    box("Front", (0.8, 0.8, 0.08), (0, 0, -0.36))  # mount plate on the push side
    cyl("Hub", 0.08, 0.36, (0, 0, -0.14), "z")
    for i in range(4):
        box("Blade%d" % i, (0.62, 0.12, 0.03), (0, 0, 0.0), rot_z=i * math.pi / 4 + 0.3)
    torus("RingBack", 0.34, 0.06, (0, 0, -0.18), "z")
    torus("RingMid", 0.34, 0.06, (0, 0, 0.12), "z")
    torus("MarkingGrille", 0.34, 0.04, (0, 0, 0.36), "z")  # the exhaust side glows
    cyl("MarkingCap", 0.06, 0.04, (0, 0, 0.04), "z")


def rocket():
    cone("Front", 0.0, 0.16, 0.2, (0, 0, -0.3), "z")  # nose at -Z
    cyl("Body", 0.16, 0.4, (0, 0, 0.0), "z")
    cone("Nozzle", 0.1, 0.2, 0.15, (0, 0, 0.275), "z")
    for i in range(4):
        a = i * math.pi / 2
        box("Fin%d" % i, (0.04, 0.14, 0.2), (math.cos(a) * 0.2, math.sin(a) * 0.2, 0.12), rot_z=-a + math.pi / 2)
    torus("MarkingBand", 0.165, 0.02, (0, 0, -0.08), "z")


def cannon():
    cyl("Front", 0.15, 0.1, (0, 0, -0.35), "z")  # muzzle
    cyl("Barrel", 0.12, 0.5, (0, 0, -0.1), "z")
    box("Breech", (0.4, 0.4, 0.25), (0, 0, 0.27))
    box("Mount", (0.3, 0.12, 0.3), (0, -0.25, 0.2))
    torus("MarkingBand", 0.125, 0.02, (0, 0, 0.0), "z")
    cyl("MarkingBore", 0.08, 0.02, (0, 0, -0.395), "z")


def flame_emitter():
    cone("Front", 0.25, 0.12, 0.25, (0, 0, -0.25), "z")  # wide nozzle at -Z
    box("Body", (0.5, 0.4, 0.4), (0, 0, 0.12))
    box("MarkingTop", (0.3, 0.03, 0.2), (0, 0.21, 0.12))
    cyl("MarkingMouth", 0.2, 0.02, (0, 0, -0.37), "z")


def steering_stick():
    box("Base", (0.8, 0.2, 0.8), (0, -0.3, 0))
    tilt = -math.radians(20)  # leans toward the front (-Z)
    cyl("Front", 0.04, 0.5, (0, -0.2 + 0.25 * math.cos(tilt), 0.25 * math.sin(tilt)), "y", tilt_x=tilt)
    sphere("MarkingHandle", 0.07, (0, -0.2 + 0.5 * math.cos(tilt), 0.5 * math.sin(tilt)))
    box("MarkingArrow", (0.3, 0.02, 0.08), (0, -0.19, -0.33))  # a strip on the front edge of the base


def spring():
    cyl("Base", 0.38, 0.08, (0, -0.36, 0))
    for i, y in enumerate((-0.2, -0.05, 0.1)):
        torus("Coil%d" % i, 0.25, 0.04, (0, y, 0))
    cyl("Front", 0.35, 0.08, (0, 0.3, 0))  # the plate that launches, on top
    cyl("MarkingPad", 0.15, 0.02, (0, 0.35, 0))


def balloon():
    box("Basket", (0.4, 0.3, 0.4), (0, -0.1, 0))
    for i in range(4):
        a = i * math.pi / 2 + math.pi / 4
        cyl("Rope%d" % i, 0.015, 0.6, (math.cos(a) * 0.2, 0.3, math.sin(a) * 0.2), verts=8)
    sphere("Front", 0.9, (0, 1.4, 0))  # the envelope
    torus("MarkingBand", 0.9, 0.04, (0, 1.4, 0))


def hover_stone():
    box("Front", (0.8, 0.25, 0.8), (0, 0, 0))
    box("MarkingTop", (0.4, 0.02, 0.4), (0, 0.13, 0))
    box("MarkingBottom", (0.4, 0.02, 0.4), (0, -0.13, 0))


def time_bomb():
    sphere("Shell", 0.3, (0, -0.05, 0))
    cyl("Front", 0.04, 0.15, (0, 0.3, 0), verts=12)  # the fuse
    torus("MarkingBand", 0.3, 0.03, (0, -0.05, 0))


def shock_emitter():
    cyl("Base", 0.3, 0.08, (0, -0.36, 0))
    cyl("Post", 0.12, 0.4, (0, -0.12, 0))
    cone("Front", 0.06, 0.0, 0.2, (0, 0.28, 0))  # the middle prong
    cone("ProngA", 0.04, 0.0, 0.16, (0.12, 0.2, 0))
    cone("ProngB", 0.04, 0.0, 0.16, (-0.12, 0.2, 0))
    torus("MarkingRing", 0.13, 0.025, (0, 0.04, 0))


def homing_cart():
    box("Deck", (0.7, 0.15, 0.7), (0, -0.15, 0))
    for x in (-0.33, 0.33):
        for z in (-0.25, 0.25):
            cyl("Wheel%d%d" % (x > 0, z > 0), 0.12, 0.08, (x, -0.28, z), "x")
    box("Front", (0.6, 0.12, 0.08), (0, -0.15, -0.36))  # bumper
    box("MarkingStripe", (0.08, 0.02, 0.5), (0, -0.07, 0))
    sphere("MarkingEye", 0.06, (0, -0.05, -0.28))


def break_on_impact():
    box("Crate", (0.7, 0.7, 0.7), (0, 0, 0))
    box("Front", (0.5, 0.02, 0.04), (0, 0.355, 0), rot_z=0.0)
    box("MarkingCrackA", (0.04, 0.5, 0.02), (0.12, 0.0, -0.355))
    box("MarkingCrackB", (0.02, 0.5, 0.04), (0.355, 0.05, 0.1))


DEVICES = [fan, rocket, cannon, flame_emitter, steering_stick, spring, balloon, hover_stone, time_bomb,
           shock_emitter, homing_cart, break_on_impact]


def main():
    os.makedirs(OUT, exist_ok=True)
    for build in DEVICES:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        _mats.clear()
        _flat.clear()
        build()
        path = os.path.join(OUT, build.__name__ + ".glb")
        bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=False, export_yup=True,
                                  export_apply=True)
        print("wrote", path)


main()
