import json
import math
import socket
import time

import bpy
from mathutils import Matrix

from .profile import profile_data, transform

PROTOCOL = 1
DEFAULT_PORT = 47960
# Pose frames are dropped, never queued, once this much output is waiting.
MAX_PENDING = 4 << 20
PROFILE_INTERVAL = .25
PREVIEW_TAG = "_xbone_preview_rotation_target_v1"


def deform_bones(rig):
    bones = [b for b in rig.data.bones if b.use_deform]
    parents = [next((p.name for p in b.parent_recursive if p.use_deform), None) for b in bones]
    return [b.name for b in bones], parents


def preview_driven(rig):
    """Bones whose evaluated pose includes XBone's own preview result."""
    return {b.name for b in rig.pose.bones for c in b.constraints
            if c.type == 'COPY_ROTATION' and c.target is not None and PREVIEW_TAG in c.target.keys()}


def input_matrices(rig, names, depsgraph=None):
    """Armature-space animation input for each named bone.

    While Blender's own XBone preview runs, it writes its solution into the rig through
    COPY_ROTATION constraints. Unreal simulates the same chains, so it must receive the pose
    before that output: driven bones and their descendants are rebuilt from their FK channels.
    """
    evaluated = rig.evaluated_get(depsgraph) if depsgraph else rig
    bones = evaluated.pose.bones
    driven = preview_driven(rig)
    if not driven:
        return [bones[n].matrix.copy() for n in names], evaluated.matrix_world.copy()
    rebuilt = {}

    def matrix(bone):
        cached = rebuilt.get(bone.name)
        if cached is not None:
            return cached
        chain = [bone] + list(bone.parent_recursive)
        if not any(b.name in driven for b in chain):
            result = bone.matrix.copy()
        else:
            parent = bone.parent
            parent_matrix = matrix(parent) if parent else Matrix.Identity(4)
            result = bone.bone.convert_local_to_pose(
                bone.matrix_basis, bone.bone.matrix_local, parent_matrix=parent_matrix,
                parent_matrix_local=parent.bone.matrix_local if parent else Matrix.Identity(4))
        rebuilt[bone.name] = result
        return result

    return [matrix(bones[n]) for n in names], evaluated.matrix_world.copy()


def pose_rows(rig, names, depsgraph=None):
    matrices, world = input_matrices(rig, names, depsgraph)
    rows = []
    for m in matrices:
        rows.extend(transform(world @ m))
    return rows


def skeleton_message(rig, bind_world):
    names, parents = deform_bones(rig)
    rest = [transform(bind_world @ rig.data.bones[n].matrix_local) for n in names]
    return dict(type="skeleton", rig=rig.name, names=names, parents=parents, rest=rest)


class Link:
    """Non-blocking line-delimited JSON connection. Pose frames never queue behind a slow peer."""

    def __init__(self, host, port, timeout=2.):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.setblocking(False)
        self.outgoing = bytearray()
        self.incoming = bytearray()
        self.dropped = 0

    def send(self, message, *, droppable=False):
        if droppable and len(self.outgoing) > MAX_PENDING:
            self.dropped += 1
            return False
        payload = json.dumps(message, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
        self.outgoing += payload.encode('utf8') + b'\n'
        self.flush()
        return True

    def flush(self):
        while self.outgoing:
            try:
                sent = self.sock.send(self.outgoing)
            except (BlockingIOError, InterruptedError):
                return
            if not sent:
                raise ConnectionError("Unreal closed the live link")
            del self.outgoing[:sent]

    def poll(self):
        self.flush()
        messages = []
        while True:
            try:
                data = self.sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                break
            if not data:
                raise ConnectionError("Unreal closed the live link")
            self.incoming += data
        while b'\n' in self.incoming:
            line, _, rest = self.incoming.partition(b'\n')
            self.incoming = bytearray(rest)
            if line.strip():
                messages.append(json.loads(line.decode('utf8')))
        return messages

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class Session:
    """One connection, bound to one armature by name."""

    def __init__(self, link, rig):
        self.link = link
        self.rig_name = rig.name
        # Object motion belongs to the pose stream. Keep the bind frame fixed for this connection.
        self.bind_world = rig.matrix_world.copy()
        self.skeleton = None
        self.last_profile = None
        self.profile_seq = 0
        self.pose_seq = 0
        self.last_pose = None
        self.last_pose_time = 0.
        self.profile_checked = 0.
        self.status = "Connecting"
        self.clock = time.monotonic()
        link.send(dict(type="hello", protocol=PROTOCOL, client=f"XBlender {bpy.app.version_string}",
                       file=bpy.data.filepath))

    @property
    def rig(self):
        rig = bpy.data.objects.get(self.rig_name)
        return rig if rig and rig.type == 'ARMATURE' else None

    def send_skeleton(self, rig):
        message = skeleton_message(rig, self.bind_world)
        if message != self.skeleton:
            self.skeleton = message
            self.link.send(message)
            self.last_pose = None

    def send_profile(self, rig, scene, layer, settings=None, *, force=False):
        data = profile_data(rig, scene, layer, bind_world=self.bind_world)
        if self.last_profile is not None and not force:
            # World-to-bind round trips introduce sub-micron noise as the rig moves.
            for current, previous in zip(data['colliders'], self.last_profile['colliders']):
                for point in ('a', 'b'):
                    if math.dist(current[point], previous[point]) < 1.e-6:
                        current[point] = previous[point]
            if data == self.last_profile:
                return None
        payload = json.dumps(data, ensure_ascii=False, allow_nan=False, sort_keys=True)
        self.last_profile = data
        self.profile_seq += 1
        # The text Unreal imports is exactly what File > Export would write.
        message = dict(type="profile", rig=rig.name, seq=self.profile_seq, profile_json=payload)
        if settings:
            message.update(unreal_mesh=settings.unreal_mesh, unreal_profile=settings.unreal_profile)
        self.link.send(message)
        return self.profile_seq

    def send_pose(self, rig, depsgraph=None, *, frame=None, stamp=None, force=False):
        if self.skeleton is None:
            self.send_skeleton(rig)
        rows = pose_rows(rig, self.skeleton['names'], depsgraph)
        now = time.monotonic()
        # Resend an unchanged pose once a second so a restarted editor picks it up.
        if rows == self.last_pose and not force and now - self.last_pose_time < 1.:
            return False
        scene = bpy.context.scene
        self.pose_seq += 1
        message = dict(type="pose", rig=rig.name, seq=self.pose_seq,
                       time=now - self.clock if stamp is None else stamp,
                       frame=scene.frame_current + scene.frame_subframe if frame is None else frame, bones=rows)
        if self.link.send(message, droppable=True):
            self.last_pose, self.last_pose_time = rows, now
            return True
        return False

    def receive(self):
        for message in self.link.poll():
            kind = message.get('type')
            if kind == 'welcome':
                self.status = f"Connected to {message.get('server', 'Unreal')}"
            elif kind == 'ack':
                text = message.get('message', '')
                self.status = ("" if message.get('ok') else "Error: ") + text
                print(f"XBone Live Link: {self.status}")


_session = None


def _settings(context=None):
    return (context or bpy.context).scene.xbone_live_link


def _redraw():
    for window in getattr(bpy.context.window_manager, 'windows', ()):
        for area in window.screen.areas:
            if area.type == 'PROPERTIES':
                area.tag_redraw()


def _disconnect(reason=None):
    global _session
    session, _session = _session, None
    if session:
        session.link.close()
    if bpy.app.timers.is_registered(_tick):
        bpy.app.timers.unregister(_tick)
    if reason:
        print(f"XBone Live Link: {reason}")
    _redraw()


def _tick():
    session = _session
    if session is None:
        return None
    try:
        settings = _settings()
        session.receive()
        rig = session.rig
        if rig is None:
            _disconnect(f"Armature {session.rig_name} no longer exists")
            return None
        context = bpy.context
        if rig.mode == 'EDIT':
            # The rest pose is being edited; resume once it is committed.
            session.skeleton = None
            return 1. / max(settings.rate, 1)
        session.send_skeleton(rig)
        now = time.monotonic()
        # XBone property edits can leave the dependency graph unchanged while paused.
        # Compare the profile on the timer; send_profile suppresses identical payloads.
        if settings.sync_profile and now - session.profile_checked >= PROFILE_INTERVAL:
            session.profile_checked = now
            try:
                session.send_profile(rig, context.scene, context.view_layer, settings)
            except ValueError as exc:
                session.status = f"Error: {exc}"
        if settings.stream_pose:
            session.send_pose(rig, context.evaluated_depsgraph_get())
        _redraw()
        return 1. / max(settings.rate, 1)
    except OSError as exc:
        _disconnect(str(exc))
        return None
    except Exception as exc:
        # Blender drops a timer that raises. End the session too, so the panel
        # does not report a connection that no longer streams.
        import traceback
        traceback.print_exc()
        _disconnect(f"Live link stopped: {exc}")
        return None


@bpy.app.handlers.persistent
def _load_pre(*_):
    if _session is not None:
        _disconnect("File closed")


def _rig(context):
    obj = context.active_object
    if obj and obj.type == 'ARMATURE' and obj.xbone_dynamics.chains:
        return obj
    rigs = [o for o in context.scene.objects if o.type == 'ARMATURE' and o.xbone_dynamics.chains]
    return rigs[0] if len(rigs) == 1 else None


class XBLL_Settings(bpy.types.PropertyGroup):
    host: bpy.props.StringProperty(name="Host", default="127.0.0.1")
    port: bpy.props.IntProperty(name="Port", default=DEFAULT_PORT, min=1, max=65535)
    sync_profile: bpy.props.BoolProperty(
        name="Sync Dynamics Settings", default=True,
        description="Send XBone chains, groups, parameters and colliders to the Unreal profile when they change")
    stream_pose: bpy.props.BoolProperty(
        name="Stream Pose", default=True,
        description="Stream the animation input pose to Unreal Live Link. Unreal simulates the dynamics itself")
    rate: bpy.props.IntProperty(name="Rate", default=60, min=1, max=240, subtype='NONE',
                                description="Pose updates per second")
    unreal_mesh: bpy.props.StringProperty(
        name="Unreal Mesh", description="Skeletal mesh path. Empty uses the binding in Unreal's project settings")
    unreal_profile: bpy.props.StringProperty(
        name="Unreal Profile", description="XBoneProfile path. Empty uses the binding in Unreal's project settings")


class XBLL_OT_connect(bpy.types.Operator):
    bl_idname = "xbone_live_link.connect"
    bl_label = "Connect to Unreal"
    bl_description = "Link the active XBone armature to the running Unreal editor"

    @classmethod
    def poll(cls, context):
        return _session is None and _rig(context) is not None

    def execute(self, context):
        global _session
        settings = _settings(context)
        try:
            link = Link(settings.host, settings.port)
        except OSError as exc:
            self.report({'ERROR'}, f"Unreal is not listening on {settings.host}:{settings.port} ({exc}). "
                        "Start XBone Live Link from Unreal's Tools menu.")
            return {'CANCELLED'}
        _session = Session(link, _rig(context))
        bpy.app.timers.register(_tick, first_interval=0., persistent=True)
        return {'FINISHED'}


class XBLL_OT_disconnect(bpy.types.Operator):
    bl_idname = "xbone_live_link.disconnect"
    bl_label = "Disconnect"

    @classmethod
    def poll(cls, context):
        return _session is not None

    def execute(self, context):
        _disconnect()
        return {'FINISHED'}


class XBLL_OT_push_profile(bpy.types.Operator):
    bl_idname = "xbone_live_link.push_profile"
    bl_label = "Send Settings Now"
    bl_description = "Send the full XBone profile to Unreal even if nothing changed"

    @classmethod
    def poll(cls, context):
        return _session is not None and _session.rig is not None

    def execute(self, context):
        try:
            _session.send_profile(_session.rig, context.scene, context.view_layer, _settings(context), force=True)
        except (ValueError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBLL_PT_live_link(bpy.types.Panel):
    bl_label = "XBone Live Link"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "physics"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return obj is not None and obj.type == 'ARMATURE'

    def draw(self, context):
        layout = self.layout
        settings = _settings(context)
        layout.use_property_split = True
        col = layout.column()
        col.enabled = _session is None
        row = col.row(align=True)
        row.prop(settings, "host")
        row.prop(settings, "port", text="")
        layout.prop(settings, "sync_profile")
        layout.prop(settings, "stream_pose")
        layout.prop(settings, "rate")
        col = layout.column()
        col.enabled = _session is None
        col.prop(settings, "unreal_mesh")
        col.prop(settings, "unreal_profile")
        if _session is None:
            layout.operator(XBLL_OT_connect.bl_idname, icon='LINKED')
        else:
            box = layout.box()
            box.label(text=f"{_session.rig_name}: {_session.status}", icon='LINKED')
            if _session.link.dropped:
                box.label(text=f"Dropped {_session.link.dropped} pose frames while Unreal was busy", icon='INFO')
            row = layout.row(align=True)
            row.operator(XBLL_OT_push_profile.bl_idname, icon='FILE_REFRESH')
            row.operator(XBLL_OT_disconnect.bl_idname, icon='UNLINKED')


classes = (XBLL_Settings, XBLL_OT_connect, XBLL_OT_disconnect, XBLL_OT_push_profile, XBLL_PT_live_link)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.xbone_live_link = bpy.props.PointerProperty(type=XBLL_Settings)
    bpy.app.handlers.load_pre.append(_load_pre)


def unregister():
    _disconnect()
    bpy.app.handlers.load_pre.remove(_load_pre)
    del bpy.types.Scene.xbone_live_link
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
