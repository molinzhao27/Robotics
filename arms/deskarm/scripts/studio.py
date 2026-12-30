"""A scale illustration of the supplied CAD beside ordinary desk equipment.

Executed by render.py in Blender. Props are illustrative and stay out of the build.
"""

import math

import bpy
from mathutils import Vector


def studio(cube, finish, mat, vec, light, scale, scene):
    def cylinder(p, r, length, color, axis="z", radius=0.32):
        rotation = {"x": (0, math.pi / 2, 0), "y": (math.pi / 2, 0, 0), "z": (0, 0, 0)}
        bpy.ops.mesh.primitive_cylinder_add(
            vertices=72,
            radius=r * scale,
            depth=length * scale,
            location=vec(p),
            rotation=rotation[axis],
        )
        return finish(bpy.context.object, color, radius)

    def lead(points, r, color):
        curve = bpy.data.curves.new("Lead", type="CURVE")
        curve.dimensions = "3D"
        curve.resolution_u = 24
        curve.bevel_depth = r * scale
        curve.bevel_resolution = 5
        spline = curve.splines.new("BEZIER")
        spline.bezier_points.add(len(points) - 1)
        for ctrl, p in zip(spline.bezier_points, points):
            ctrl.co = vec(p)
            ctrl.handle_left_type = ctrl.handle_right_type = "AUTO"
        ob = bpy.data.objects.new("Lead", curve)
        scene.collection.objects.link(ob)
        curve.materials.append(mat(color))

    cube((626, 20, -10), (1328, 780, 20), "e3e2dd", 1.2)
    cube((0, 600, 190), (4000, 12, 2400), "b9b7ae", 1)
    cube((-440, 100, 180), (12, 2100, 2200), "888d89", 1)
    cube((0, 0, -775), (3800, 3800, 12), "9b9992", 2)
    for s in (-1, 1):
        x = -75
        cube((x, s * 11, -51), (6.4, 9, 17), "323739", 1)
        lead(
            [(x, s * 11, -59), (x - 1, s * 11, -85), (-84, s * 11, -138), (-92, s * 15, -330)],
            2,
            "34373b",
        )
    lead([(-43, 4, 20), (-60, 3, 20), (-73, 4, 13), (-75, 6, -6)], 1.55, "343639")

    # Monitor and foot. The separate keyboard sits beyond the spring test bank.
    cube((362, 244, 4), (223, 165, 8), "8a9297", 3.8)
    cube((362, 266, 100), (61, 24, 190), "8a9297", 6)
    cube((374, 259, 263), (621, 21, 365), "33383d", 8)
    cube((374, 247, 263), (615, 4, 358), "171b20", 1.7)
    cube((374, 244.7, 264), (606, 1, 345), "242e36", 0.38)
    n = mat("242e36").node_tree.nodes["Principled BSDF"]
    n.inputs["Emission Color"].default_value = (0.043, 0.074, 0.084, 1)
    n.inputs["Emission Strength"].default_value = 0.45
    legends = [
        ["esc"] + [f"F{k}" for k in range(1, 15)],
        list("`1234567890-=") + ["delete"],
        ["tab"] + list("QWERTYUIOP[]") + [""],
        ["caps"] + list("ASDFGHJKL;'") + ["return"],
        ["shift"] + list("ZXCVBNM,./") + ["shift"],
        ["ctrl", "alt", "cmd", "", "cmd", "alt", "", "", ""],
    ]
    cube((402, -29, 1.25), (294, 112, 2.5), "333739", 1.2)
    cube((402, -29, 5.75), (298, 116, 8), "9ca1a2", 3.7)
    cube((402, -29, 9.2), (291, 109, 2.7), "393d40", 1.3)
    pitch = 19.05
    for row, units in enumerate(
        (
            [1] * 15,
            [1] * 13 + [2],
            [1.5] + [1] * 12 + [1.5],
            [1.75] + [1] * 11 + [2.25],
            [2.25] + [1] * 10 + [2.75],
            [1.25, 1.25, 1.25, 6.25, 1, 1, 1, 1, 1],
        )
    ):
        x = 402 - 7.5 * pitch
        for col, u in enumerate(units):
            width = u * pitch
            if x < 550:
                color = "343a3e" if (row + col) % 2 else "383e42"
                z = 12.8 if row else 12.7
                w = width - 1.85
                y = -29 + pitch * (2.5 - row)
                cube((x + width / 2, y, z), (w, 17.1, 5.7), color, 1.6)
                ink = legends[row][col]
                if ink:
                    bpy.ops.object.text_add(location=vec((x + width / 2, y, z + 2.87)))
                    text = bpy.context.object
                    text.data.body = ink
                    text.data.size = scale * (3.1 if len(ink) > 1 else 4.25)
                    text.data.align_x = "CENTER"
                    text.data.align_y = "CENTER"
                    text.data.materials.append(mat("c2c8c9"))
            x += width

    # One plain notebook with a graphite-coloured pen on its cover, far behind the arm.
    cube((64, 288, 1.4), (144, 202, 2.8), "516763", 1.2)
    cube((64, 288, 10), (139, 196, 16), "d3ccb7", 1.55)
    cube((64, 288, 19), (144, 202, 2.4), "516763", 1.12)
    cylinder((18, 290, 24.35), 4.15, 133, "303335", "y")
    cylinder((18, 356, 24.35), 4.15, 6, "85898e", "y")
    cylinder((18, 220.5, 24.35), 2.8, 9, "85898e", "y")
    cube((18, 334, 28.8), (3.5, 32, 1.65), "85898e", 0.72)

    # Slight perspective, with the work surface still level in world coordinates.
    camera = scene.camera
    camera.data.type = "PERSP"
    camera.data.lens = 64
    focus = Vector(vec((94, 10, 106)))
    camera.location = focus + Vector((0.59, -1, 0.48)).normalized() * 11.52
    camera.rotation_euler = (focus - camera.location).to_track_quat("-Z", "Y").to_euler()
    camera.data.dof.use_dof = True
    camera.data.dof.focus_distance = 11.47
    camera.data.dof.aperture_fstop = 0.51
    camera.data.dof.aperture_blades = 8
    scene.view_settings.exposure = -0.66
    scene.view_settings.look = "AgX - High Contrast"
    for name in ["Key", "Rim", "Fill"]:
        bpy.data.lights[name].energy *= {"Key": 0.95, "Rim": 1.14, "Fill": 0.7}[name]
    light("Soft fill", (90, -270, 171), 96, 2.15, (85, 0, 130))
    light("Edge", (-227, 240, 477), 320, 3.15, (60, 8, 123))
    light("Window", (-180, -120, 770), 230, 6.5, (50, 0, 90))
