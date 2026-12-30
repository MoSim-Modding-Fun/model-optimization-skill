# A small extra scene that holds only the objects being rendered. Rendering one part from the robot's own scene makes
# Blender re-check every other (hidden) object for each image: 0.37 s per 256 px image on a 3,200-object robot, 0.022 s
# from a scene with just the part. The objects themselves are linked, so modifiers, materials and parents are the real ones.
#   ps = PartScene(bpy.context.scene); sc = ps.scene   (set the render settings on ps.scene)
#   ps.show(objects)                                   (replaces what was shown)
# shard(): (k, n) from SIMPLIFY_SHARD=k/n, so several Blenders can share a list of renders; (0, 1) without it.
# SIMPLIFY_CLASSIC=1 goes back to hiding everything else in the robot's own scene.
import os
import bpy

CLASSIC = os.environ.get("SIMPLIFY_CLASSIC", "") == "1"


def shard():
    v = os.environ.get("SIMPLIFY_SHARD", "0/1").split("/")
    return int(v[0]), int(v[1])


class PartScene:
    def __init__(s, src):
        s.src, s.meshes, s.shown = src, [o for o in src.objects if o.type == 'MESH'], []
        if CLASSIC:
            s.scene = src
            return
        s.scene = bpy.data.scenes.new("parts")
        s.scene.world = src.world
        s.scene.view_settings.look = 'None'
        bpy.context.window.scene = s.scene  # a render of a scene that is not the active one keeps most of the cost

    def show(s, objs):
        objs = list(objs)
        if CLASSIC:
            names = {o.name for o in objs}
            for o in s.meshes:
                o.hide_render = o.name not in names
            return
        c = s.scene.collection.objects
        for o in s.shown:
            c.unlink(o)
        for o in objs:
            o.hide_render = False
            c.link(o)
        s.shown = objs
