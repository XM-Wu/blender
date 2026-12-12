"""Run with --factory-startup and an XBone character file, e.g. Hoshina.blend."""
import json
from pathlib import Path
import socket
import tempfile

import bpy
from xbone_unreal import live_link


def check():
    ctx = bpy.context
    rig = next(o for o in ctx.scene.objects if o.type == 'ARMATURE' and o.xbone_dynamics.chains)
    ctx.view_layer.objects.active = rig
    assert bpy.types.XBLL_PT_live_link.poll(ctx)
    settings = ctx.scene.xbone_live_link
    assert settings.rate == 60 and settings.port == 47960
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'test.xbone.json'
        assert bpy.ops.export_scene.xbone_dynamics(filepath=str(path)) == {'FINISHED'}
        exported = json.loads(path.read_text(encoding='utf8'))
    with socket.socket() as listener:
        listener.bind(('127.0.0.1', 0))
        listener.settimeout(3)
        listener.listen()
        settings.port = listener.getsockname()[1]
        assert bpy.ops.xbone_live_link.connect() == {'FINISHED'}
        try:
            peer, _ = listener.accept()
            with peer:
                peer.settimeout(3)
                assert live_link._tick() > 0
                with peer.makefile('rb') as stream:
                    hello, skeleton, profile, pose = [json.loads(stream.readline()) for _ in range(4)]
                    assert [m['type'] for m in (hello, skeleton, profile, pose)] == [
                        'hello', 'skeleton', 'profile', 'pose']
                    assert 10 * len(skeleton['names']) == len(pose['bones']) > 0
                    assert json.loads(profile['profile_json']) == exported
                    assert bpy.ops.xbone_live_link.push_profile() == {'FINISHED'}
                    assert json.loads(stream.readline())['seq'] == profile['seq'] + 1
                    # A malformed message must end the session, not leave it reported as connected.
                    peer.sendall(b'not json\n')
                    assert live_link._tick() is None
                    assert live_link._session is None
                    print('Live Link passed:', rig.name, len(skeleton['names']), 'bones')
        finally:
            if live_link._session is not None:
                assert bpy.ops.xbone_live_link.disconnect() == {'FINISHED'}
            assert not bpy.app.timers.is_registered(live_link._tick)


check()
