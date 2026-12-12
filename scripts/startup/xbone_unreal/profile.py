import json
from pathlib import Path
import tempfile

import bpy
from bpy_extras.io_utils import ExportHelper
from mathutils import Quaternion, Vector
import xbone_dynamics as xb

def transform(matrix):
    pos, rot, scale = matrix.decompose()
    return [*pos, rot.x, rot.y, rot.z, rot.w, *scale]


def author_parameters(owner, depths, global_gravity):
    from _xbone_presets import capture
    params = capture(owner)
    values = params['values']
    params['effective_gravity'] = values['gravity'] if values['use_custom_gravity'] else global_gravity
    tree_owner = xb.parameter_owner(owner,'depth_curves') if hasattr(owner,'overrides') else owner
    samples = {}
    for field, curve in values['depth_curves'].items():
        if not curve['mute']:
            mapping = tree_owner.depth_curves.nodes[field].mapping
            xs = sorted(set(depths) | {i/64 for i in range(65)} |
                        {x for x, _, _ in curve['points'] if 0 <= x <= 1})
            samples[field] = [[x,mapping.evaluate(mapping.curves[0],x)] for x in xs]
    params['curve_samples'] = samples
    return params


def follow_binding(rig, root, bind_world):
    cards = [c for c in root.constraints if c.type=='MULTI_BONE_POSITION_FOLLOW' and not c.mute and c.influence>0]
    if not cards or (root.bone.use_connect and root.parent):
        return None
    if len(cards)!=1:
        raise ValueError(f"{root.name}: multiple position-follow cards on one chain root")
    card = cards[0]
    parent_bind = bind_world @ root.parent.bone.matrix_local if root.parent else bind_world
    rows = []
    for t in card.targets:
        if t.is_bound and t.weight>0:
            if t.target!=rig or not t.subtarget:
                raise ValueError(f"{root.name}: position follow requires a target on the exported skeleton")
            rows.append(dict(bone=t.subtarget, weight=t.weight, bind=list(parent_bind @ Vector(t.bind_position))))
    return dict(influence=card.influence, baked_input=True, targets=rows) if rows else None


def profile_data(rig, scene, layer, *, bind_world=None):
    if bind_world is None:
        bind_world = rig.matrix_world
    config = rig.xbone_dynamics
    settings = list(config.chains)
    states = [xb.chain_state(rig,cfg) for cfg in settings]
    # Preserve disabled chains so that they can be enabled in the UE asset editor.
    preview = xb.Preview(rig, scene, layer, chain_states=states)
    bones = [bone for bone in rig.data.bones if bone.use_deform]
    names = [bone.name for bone in bones]
    routes = xb.collider_routes(config, settings)
    swing_frames = {}
    chains = []
    armature_normal = bind_world.to_3x3().inverted().transposed() @ Vector((0,1,0))
    group_depths = {g.name:set() for g in config.groups}
    for i, (chain, cfg) in enumerate(zip(preview.chains, settings)):
        missing = set(chain.names).difference(names)
        if missing:
            raise ValueError(f"{cfg.root}: joints missing from the deform skeleton: {sorted(missing)}")
        rear = xb.parameter_owner(cfg,'backward_distance')
        owner = xb.parameter_owner(cfg, 'gravity')
        values = chain.segment_values(cfg, rig)
        for j in range(1,len(values)):
            parent = chain.names[chain.parents[j]]
            if parent not in swing_frames:
                basis = (bind_world @ rig.data.bones[parent].matrix_local).to_3x3()
                primary = rig.data.xbone_primary_axis
                swing_frames[parent] = [list(basis.col['XYZ'.index(axis)].normalized())
                                        for axis in (primary, *xb.SWING_AXES[primary])]
        masks = [sum(1<<k for k,(field,_,_) in enumerate(xb.PARAMETERS)
                     if getattr(rig.pose.bones[n].xbone_dynamics_override,'use_'+field)) for n in chain.names]
        if cfg.group_id in group_depths:
            group_depths[cfg.group_id].update(chain.fractions)
        chains.append(dict(names=chain.names, parents=chain.parents, values=values,
                           gravity=owner.gravity if owner.use_custom_gravity else config.gravity,
                           depth=preview.depths[i], colliders=list(routes[i]), group=cfg.group_id,
                           enabled=cfg.enabled, overrides=sorted(cfg.overrides), joint_overrides=masks,
                           tuning=author_parameters(cfg,chain.fractions,config.gravity),
                           elasticity=xb.parameter_owner(cfg,'use_axial_elasticity').use_axial_elasticity,
                           max_stretch=xb.parameter_owner(cfg,'max_stretch').max_stretch,
                           max_compression=xb.parameter_owner(cfg,'max_compression').max_compression,
                           rear_enabled=rear.limit_backward_drift, rear_axis=list(armature_normal.normalized()),
                           rear_distance=rear.backward_distance/armature_normal.length,
                           follow=follow_binding(rig,rig.pose.bones[cfg.root],bind_world)))
    groups = []
    # A muted strand must not intercept its two enabled neighbours in an ordered strip.
    # Keep whole muted groups connected internally for when the user unmutes the group.
    for enabled in (True,False):
        ids=[i for i,c in enumerate(settings) if c.enabled==enabled]
        networks=xb.lateral.networks(config,[states[i] for i in ids],[preview.depths[i] for i in ids],
                                     rig.data.bones,[settings[i] for i in ids])
        for key, links in networks:
            groups.append(dict(members=[ids[i] for i in links.members], edges=links.edges.tolist(),
                               rest=[list(bind_world.to_3x3() @ Vector(v)) for v in links.rest],
                               strength=config.groups[key].lateral_stiffness))
    author_groups={g.name:dict(name=g.label or g.name, enabled=g.enabled,
                               tuning=author_parameters(g,group_depths[g.name],config.gravity)) for g in config.groups}
    for g in config.groups:
        included={link.name for link in g.collider_links}
        excluded={link.name for link in g.excluded_colliders}
        author_groups[g.name]['default_colliders']=[i for i,col in enumerate(config.colliders)
            if (col.use_globally or col.collider_id in included) and col.collider_id not in excluded]
    colliders = []
    for c in config.colliders:
        end_bone = c.end if c.shape=='CAPSULE' else ''
        if c.bone not in names or (end_bone and end_bone not in names):
            raise ValueError(f"{c.bone}: collider attachment is missing from the deform skeleton")
        a,b,radius = xb.collision.capsule(rig,c)[:3]
        bind = bind_world @ rig.data.bones[c.bone].matrix_local
        inverse = (rig.matrix_world @ rig.pose.bones[c.bone].matrix).inverted()
        bind_rot=bind.to_quaternion()
        turn=bind_rot @ Quaternion(c.axis_rotation).normalized() @ bind_rot.inverted()
        colliders.append(dict(bone=c.bone,a=list(bind @ (inverse @ a)),b=list(bind @ (inverse @ b)),radius=radius,
                              global_default=c.use_globally,fill_color=list(c.fill_color),
                              end_bone=end_bone, end_radius=c.end_radius, separate_radii=c.shape=='CAPSULE' and c.separate_radii,
                              axis_rotation=[turn.x,turn.y,turn.z,turn.w], height=c.get('cylinder_height',-1.)))
    parents = [next((p.name for p in bone.parent_recursive if p.use_deform),None) for bone in bones]
    return dict(format="XBoneDynamics",version=3,space="BlenderWorldMeters",rig=rig.name,names=names,parents=parents,
                swing_frames=swing_frames, scene_collision=config.use_scene_collision, author_groups=author_groups,
                rest=[transform(bind_world @ b.matrix_local) for b in bones],
                chains=chains,groups=groups,colliders=colliders)


def write_profile(path, rig, scene, layer):
    data = profile_data(rig, scene, layer)
    payload = json.dumps(data,ensure_ascii=False,allow_nan=False,indent=1)
    path = Path(path)
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix='.tmp',delete=False) as tmp:
        temp_path = Path(tmp.name)
    try:
        temp_path.write_text(payload,encoding='utf8')
        temp_path.replace(path)
    finally:
        temp_path.unlink(missing_ok=True)
    return data


class ExportXBoneProfile(bpy.types.Operator, ExportHelper):
    bl_idname = "export_scene.xbone_dynamics"
    bl_label = "Export XBone Dynamics for Unreal"
    filename_ext = ".xbone.json"
    filter_glob: bpy.props.StringProperty(default="*.xbone.json", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        rig = context.active_object
        return bool(rig and rig.type=='ARMATURE' and rig.mode in {'OBJECT','POSE'} and rig.xbone_dynamics.chains)

    def execute(self, context):
        try:
            write_profile(self.filepath,context.active_object,context.scene,context.view_layer)
        except (ValueError, OSError, RuntimeError) as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


def menu_export(self, context):
    self.layout.operator(ExportXBoneProfile.bl_idname,text="XBone Dynamics for Unreal (.xbone.json)")


def register():
    bpy.utils.register_class(ExportXBoneProfile)
    bpy.types.TOPBAR_MT_file_export.append(menu_export)


def unregister():
    bpy.types.TOPBAR_MT_file_export.remove(menu_export)
    bpy.utils.unregister_class(ExportXBoneProfile)
