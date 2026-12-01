# SPDX-FileCopyrightText: 2009-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from __future__ import annotations

# support reloading sub-modules
if "bpy" in locals():
    from importlib import reload
    _modules_loaded[:] = [reload(val) for val in _modules_loaded]
    del reload

_modules = [
    "add_mesh_torus",
    "anim",
    "assets",
    "bone_selection_sets",
    "clip",
    "connect_to_output",
    "console",
    "constraint",
    "copy_global_transform",
    "file",
    "geometry_nodes",
    "grease_pencil",
    "image",
    "image_as_planes",
    "mesh",
    "mesh_omni_outset",
    "node",
    "object",
    "object_align",
    "object_quick_effects",
    "object_quick_lattice",
    "object_randomize_transform",
    "presets",
    "render",
    "retopology",
    "rigidbody",
    "screen_play_rendered_anim",
    "skin_layers",
    "skin_layers_io",
    "skin_layers_tools",
    "skin_weight_slider",
    "sequencer",
    "spreadsheet",
    "userpref",
    "uv_tools",
    "uv_tools_texel_pack",
    "uv_tools_transform",
    "uv_tools_fit_align",
    "uvcalc_follow_active",
    "uvcalc_lightmap",
    "uvcalc_transform",
    "vertexpaint_dirt",
    "view3d",
    "world",
    "workplane",
    "wm",
]

import bpy

if bpy.app.build_options.freestyle:
    _modules.append("freestyle")

__import__(name=__name__, fromlist=_modules)
_namespace = globals()
_modules_loaded = [_namespace[name] for name in _modules]
del _namespace


def register():
    from bpy.utils import register_class
    from . import (
        bone_selection_sets,
        copy_global_transform,
        mesh_omni_outset,
    )

    for mod in _modules_loaded:
        for cls in mod.classes:
            register_class(cls)

    bone_selection_sets.register()
    copy_global_transform.register()
    mesh_omni_outset.register()
    retopology.register()
    workplane.register()
    skin_layers.register()
    skin_layers_tools.register()
    skin_weight_slider.register()
    uv_tools.register()
    uv_tools_texel_pack.register()
    uv_tools_fit_align.register()
    uv_tools_transform.register()


def unregister():
    from bpy.utils import unregister_class
    from . import (
        bone_selection_sets,
        copy_global_transform,
        mesh_omni_outset,
    )

    bone_selection_sets.unregister()
    copy_global_transform.unregister()
    mesh_omni_outset.unregister()
    retopology.unregister()
    workplane.unregister()
    skin_layers_tools.unregister()
    skin_weight_slider.unregister()
    skin_layers.unregister()
    uv_tools_texel_pack.unregister()
    uv_tools_fit_align.unregister()
    uv_tools_transform.unregister()
    uv_tools.unregister()

    for mod in reversed(_modules_loaded):
        for cls in reversed(mod.classes):
            if cls.is_registered:
                unregister_class(cls)
