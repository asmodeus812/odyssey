"""Make the scene of `build fit`: the hand of tools/fit.py on the keys, once for each pose, side by side. In Blender:

    flatpak run org.blender.Blender -b --factory-startup --python tools/render/fit.py -- \\
        [--data DIR] [--case DIR] [--out FILE]

--data: the folder that tools/fit.py wrote (default out/fit/); --case: a folder of case parts, to have the case around
the keys; --out: the scene (default bin/fit/fit.blend).

Each pose is a collection with its own keys and hand, and a label that says how much room each finger has. A key pressed
all the way is orange, one pressed only partly yellow, one that its finger is too short for blue. A row holds one kind of
pose: whole rows of keys, then the index finger, the pinky and the thumb alone.
"""

import argparse
import json
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render as studio  # noqa: E402
from render import MM, REPO, find_node  # noqa: E402

SKIN, CASE, TEXT = (0.56, 0.25, 0.14, 1.0), (0.05, 0.05, 0.055, 1.0), (0.9, 0.9, 0.9, 1.0)
CAP, PRESSED, MISSED = (0.30, 0.28, 0.25, 1.0), (0.75, 0.14, 0.03, 1.0), (0.05, 0.22, 0.70, 1.0)
PARTLY = (0.80, 0.50, 0.03, 1.0)
SWITCH = (0.04, 0.04, 0.045, 1.0)
PALM_LENGTH, WRIST, PALM_DROP = 0.85, 0.75, 0.30  # shares of the middle finger, of the knuckles' width, of the length
BONES = ('base', 'middle', 'end')
ALONE = ('index', 'pinky', 'thumb')  # the fingers with a row of poses of their own
STEP, STEP_CASE = (215.0, 315.0), (330.0, 460.0)  # mm from one pose to the next, to the side and in depth; with a case
VIEW = Vector((-0.35, 0.60, 0.72))  # from where the camera looks: over the number row, beside the little finger
THUMB_TURN = 85.0  # deg that the poses of the thumb are turned, to show its side
TEXT_SIZE, LABEL = 7.0, 0.27  # mm; how far a label is in front of its keys, as a share of the step


def object_color_material(name, rough):
    """A material that takes its colour from its object, so that the poses can share a mesh."""
    material = studio.make_material(name, CAP[:3], rough)
    tree = material.node_tree
    info = tree.nodes.new('ShaderNodeObjectInfo')
    tree.links.new(info.outputs['Color'], find_node(tree, 'BSDF_PRINCIPLED').inputs['Base Color'])
    return material


def hull_object(name, balls, collection, material):
    """The hull of some balls (middle, radius), in mm."""
    bm = bmesh.new()
    for middle, radius in balls:
        bmesh.ops.create_uvsphere(bm, u_segments=48, v_segments=32, radius=radius * MM,
                                  matrix=Matrix.Translation(Vector(middle) * MM))
    bmesh.ops.delete(bm, geom=bm.faces[:], context='FACES_ONLY')  # only the points: the hull makes its own faces
    bmesh.ops.convex_hull(bm, input=bm.verts)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context='VERTS')
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    mesh.shade_smooth()
    mesh.materials.append(material)
    return studio.add_object(name, mesh, collection)


def unit(v):
    return v / np.linalg.norm(v)


def bone_frames(joints):
    """The matrix of each bone (mm): at its start, x along it, y across the finger."""
    joints = np.array(joints)
    across = unit(np.cross(joints[1] - joints[0], joints[3] - joints[0]))
    frames = []
    for start, end in zip(joints, joints[1:]):
        x = unit(end - start)
        matrix = np.eye(4)
        matrix[:3, :3] = np.c_[x, across, np.cross(x, across)]
        matrix[:3, 3] = start * MM
        frames.append(Matrix(matrix.tolist()))
    return frames


def make_palm(home, radii, collection, skin):
    """The back of the hand, only to look at: the settings have no palm."""
    fingers = [finger for finger in home if finger != 'thumb']
    knuckles = np.array([home[finger]['joints'][0] for finger in fingers])
    size = np.array([radii[finger][0] for finger in fingers])
    middle = np.array(home['middle']['joints'])
    length = PALM_LENGTH * np.linalg.norm(np.diff(middle, axis=0), axis=1).sum()
    wrist = knuckles.mean(0) + WRIST * (knuckles - knuckles.mean(0)) + (0, -length, -PALM_DROP * length)
    # between two fingers: one hull over all would fill the arch of the knuckles. Then between the index finger and
    # the thumb
    hulls = [list(zip(np.r_[knuckles[i:i + 2], wrist[i:i + 2]], [*size[i:i + 2]] * 2)) for i in range(3)]
    thumb = np.array(home['thumb']['joints'])
    middle_of_ball = (thumb[0] + thumb[1]) / 2
    hulls.append([(wrist[-1], size[-1]), ((knuckles[-1] + wrist[-1]) / 2, size[-1]), (thumb[0], radii['thumb'][0]),
                  (middle_of_ball, radii['thumb'][1])])
    bm = bmesh.new()
    for balls in hulls:
        part = hull_object('palm', balls, collection, skin)
        bm.from_mesh(part.data)
        bpy.data.objects.remove(part)
    mesh = bpy.data.meshes.new('palm')
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(skin)
    palm = studio.add_object('palm', mesh, collection)
    remesh = palm.modifiers.new('one skin', 'REMESH')
    remesh.mode, remesh.voxel_size, remesh.use_smooth_shade = 'VOXEL', 1.2 * MM, True
    smooth = palm.modifiers.new('soft', 'SMOOTH')
    smooth.factor, smooth.iterations = 0.5, 25
    bpy.context.view_layer.update()
    skin_mesh = bpy.data.meshes.new_from_object(palm.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(palm)
    return skin_mesh


class Parts:
    """The meshes of the keys, the hand and the case. All poses share them."""

    def __init__(self, data, folder, case_dir):
        scratch = bpy.context.scene.collection
        self.data = data
        cap, skin = object_color_material('cap', 0.5), object_color_material('skin', 0.55)
        self.switch = studio.load_switch_mesh(scratch, folder)
        self.caps = {}
        for name in {studio.cap_name(key) for key in data['keys']}:
            self.caps[name] = studio.load_cap_mesh(scratch, name, folder)
            self.caps[name].materials.clear()
            self.caps[name].materials.append(cap)
        home = data['poses']['home']['fingers']
        self.bones = {}
        for finger, radii in data['radii'].items():
            lengths = np.linalg.norm(np.diff(home[finger]['joints'], axis=0), axis=1)
            for i, length in enumerate(lengths):
                balls = [((0, 0, 0), radii[i]), ((length, 0, 0), radii[i + 1])]
                self.bones[finger, i] = studio.take_mesh(hull_object(BONES[i], balls, scratch, skin))
        self.palm = make_palm(home, data['radii'], scratch, skin)
        self.case = {}
        if case_dir:
            material = object_color_material('case', 0.45)
            for name, objects in studio.load_case(scratch, case_dir).items():
                studio.set_material(objects[0], material)
                self.case[name] = studio.take_mesh(objects[0])

    def add(self, name, mesh, color, matrix, root, collection):
        obj = studio.add_object(name, mesh, collection)
        obj.color, obj.parent, obj.matrix_local = color, root, matrix
        return obj

    def add_pose(self, name, collection, root):
        """The keys, the hand and the case of a pose, hung on its root."""
        pose = self.data['poses'][name]
        fingers = {at['key']: at for at in pose['fingers'].values()}
        for key in self.data['keys']:
            kid, frame = key['id'], studio.to_metres(key['matrix'])
            down, color = Matrix(), CAP
            if kid in pose['pressed']:
                at = fingers[kid]
                down = Matrix.Translation((0, 0, -at['down'] * MM))
                color = PRESSED if not at['short'] else PARTLY if at['down'] else MISSED
            self.add('cap ' + kid, self.caps[studio.cap_name(key)], color, frame @ down, root, collection)
            self.add('switch ' + kid, self.switch, SWITCH, frame, root, collection)
        for finger, at in pose['fingers'].items():
            for i, frame in enumerate(bone_frames(at['joints'])):
                self.add('%s %s' % (finger, BONES[i]), self.bones[finger, i], SKIN, frame, root, collection)
        self.add('palm', self.palm, SKIN, Matrix(), root, collection)
        for part, mesh in self.case.items():
            self.add(part, mesh, CASE, Matrix(), root, collection)


def places(names):
    """The column and the row of each pose."""
    rows = [[name for name in names if name.split()[0] not in ALONE]]
    rows += [[name for name in names if name.split()[0] == finger] for finger in ALONE]
    return {name: (i, j) for j, row in enumerate([row for row in rows if row]) for i, name in enumerate(row)}


def add_label(text, at, turn, collection):
    """What a pose says, upright before the camera."""
    curve = bpy.data.curves.new('label', 'FONT')
    curve.body, curve.size, curve.align_x = '\n'.join(text), TEXT_SIZE * MM, 'CENTER'
    label = studio.add_object('label', curve, collection)
    label.color = TEXT
    label.matrix_world = Matrix.Translation(at) @ turn


def make_scene(parts, step):
    """All poses in rows, as the camera sees them: the first at the top left."""
    scene = bpy.context.scene
    turn = VIEW.to_track_quat('Z', 'Y').to_matrix().to_4x4()
    right = turn.to_3x3().col[0]
    away = Vector((-VIEW.x, -VIEW.y, 0)).normalized()
    middle = sum((studio.to_metres(key['matrix']).translation for key in parts.data['keys']), Vector())
    middle /= len(parts.data['keys'])
    middle.z = 0
    grid = places(list(parts.data['poses']))
    for name, (column, row) in grid.items():
        collection = bpy.data.collections.new(name)
        scene.collection.children.link(collection)
        root = studio.add_object(name, None, collection)
        root.empty_display_size = 0.01
        at = (column * step[0] * right - row * step[1] * away) * MM
        angle = np.radians(THUMB_TURN if name.startswith('thumb') else 0.0)
        root.matrix_world = Matrix.Translation(at) @ Matrix.Rotation(angle, 4, 'Z') @ Matrix.Translation(-middle)
        parts.add_pose(name, collection, root)
        add_label(parts.data['poses'][name]['text'], at - LABEL * step[1] * MM * away, turn, collection)
    columns, rows = (max(place[i] for place in grid.values()) + 1 for i in (0, 1))
    centre = ((columns - 1) / 2 * step[0] * right - (rows - 1.14) / 2 * step[1] * away) * MM
    camera = studio.add_camera(centre + 3 * VIEW, centre, 50)
    camera.data.type = 'ORTHO'
    height = rows * step[1] * VIEW.normalized().z
    camera.data.ortho_scale = 1.08 * max(columns * step[0], height * 1.6) * MM
    scene.render.resolution_x, scene.render.resolution_y = 3200, 2000
    sun = bpy.data.lights.new('sun', 'SUN')
    sun.energy, sun.angle = 3.0, 0.3
    studio.aim(studio.add_object('sun', sun, scene.collection), (-0.1, 0.35, 0.6), (0, 0, 0))
    studio.set_world()


def save_scene(path):
    """Save the scene so that it opens looking through the camera, with the colours of the objects."""
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                space.region_3d.view_perspective = 'CAMERA'
                space.shading.type, space.shading.color_type = 'SOLID', 'OBJECT'
                space.shading.show_cavity = space.shading.show_shadows = True
                space.overlay.show_relationship_lines = space.overlay.show_floor = False
    bpy.context.preferences.filepaths.save_version = 0  # no fit.blend1
    bpy.ops.wm.save_as_mainfile(filepath=path, compress=True)
    print('wrote', path)


def parse_args():
    parser = argparse.ArgumentParser(prog='fit.py')
    parser.add_argument('--data', default=os.path.join(REPO, 'out', 'fit'))
    parser.add_argument('--case', help='folder of the case parts (default: no case)')
    parser.add_argument('--out', default=os.path.join(REPO, 'bin', 'fit', 'fit.blend'))
    own = sys.argv[sys.argv.index('--') + 1 :] if '--' in sys.argv else []
    return parser.parse_args(own)


def main():
    args = parse_args()
    with open(os.path.join(args.data, 'fit.json')) as f:
        data = json.load(f)
    for obj in list(bpy.data.objects):  # those that Blender starts with
        bpy.data.objects.remove(obj)
    parts = Parts(data, os.path.join(args.data, 'models'), args.case)
    make_scene(parts, STEP_CASE if args.case else STEP)
    bpy.context.view_layer.update()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    save_scene(os.path.abspath(args.out))


main()
