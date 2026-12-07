# SPDX-License-Identifier: GPL-2.0-or-later
"""Surface shading and wire overlays for the preview viewport."""


def set_display(space, mode):
    if mode not in {'SOLID', 'TEXTURE'}:
        raise ValueError(f"Unknown preview display mode: {mode}")
    space.shading.type = 'SOLID'
    space.shading.color_type = 'TEXTURE' if mode == 'TEXTURE' else 'MATERIAL'
    space.shading.light = 'STUDIO'
    space.shading.show_xray = False
    space.shading.show_shadows = False


def set_wire_overlay(space, enabled):
    if enabled:
        space.overlay.show_overlays = True
    space.overlay.show_wireframes = enabled


def prepare_viewport(space, wire):
    overlay = space.overlay
    for name in ("show_floor", "show_ortho_grid", "show_axis_x", "show_axis_y", "show_axis_z",
                 "show_text", "show_stats", "show_cursor", "show_extras", "show_relationship_lines",
                 "show_object_origins", "show_object_origins_all", "show_outline_selected"):
        setattr(overlay, name, False)
    overlay.wireframe_threshold = 1.0
    overlay.show_overlays = True
    set_wire_overlay(space, wire)
    space.show_region_header = True
    space.show_region_tool_header = False
    space.show_region_toolbar = False
    space.show_region_ui = False
    # Object-type filters affect drawing only: rigs, lattices and collision helpers
    # still drive their dependent meshes in the evaluated scene.
    for kind in ('armature', 'lattice', 'light', 'light_probe', 'speaker', 'camera'):
        setattr(space, "show_object_viewport_" + kind, False)
