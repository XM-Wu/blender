# SPDX-License-Identifier: GPL-2.0-or-later
"""Identify authored simulation inputs for a private scene copy."""


def capture_xbone_session(scene):
    """Record which baked channels the running solver temporarily muted."""
    import xbone_dynamics as xb

    session = xb._session
    if session is None or session.scene != scene:
        return None
    rig = session.rig
    suspended = {con.as_pointer() for con in getattr(session, 'active_bake_constraints', ())}
    restore = [[bone.name, con.name] for bone, con in xb.timeline.constraints(rig, rig.xbone_dynamics.baked_target)
               if con.as_pointer() in suspended]
    return {"rig": rig.name, "restore": restore, "had_animation_data": session.had_animation_data}


def scene_point_caches(scene):
    if scene.rigidbody_world:
        yield scene, scene.rigidbody_world.point_cache
    pending = list(scene.objects)
    seen = set()
    while pending:
        obj = pending.pop()
        if obj in seen:
            continue
        seen.add(obj)
        if obj.instance_type == 'COLLECTION' and obj.instance_collection:
            pending.extend(obj.instance_collection.all_objects)
        for mod in obj.modifiers:
            if mod.type in {'CLOTH', 'SOFT_BODY'}:
                yield obj, mod.point_cache
            elif mod.type == 'DYNAMIC_PAINT' and mod.canvas_settings:
                for surface in mod.canvas_settings.canvas_surfaces:
                    yield obj, surface.point_cache
        for system in obj.particle_systems:
            yield obj, system.point_cache
