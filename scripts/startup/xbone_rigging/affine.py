# SPDX-License-Identifier: GPL-2.0-or-later
"""Extract Maya-style rotation from an affine transform before reapplying parent scale."""
from mathutils import Matrix, Vector


class LocalFrames:
    def __init__(self, arm):
        self.edit = arm.edit_bones
        self.collection = arm.collections["Mechanism"]
        self.frames = []

    def bone(self, name, frame, parent=None):
        b = self.edit.new(name)
        b.head = frame.translation
        b.tail = b.head + Vector((0, .01, 0))
        b.matrix = frame
        b.parent = parent
        b.use_deform = False
        for collection in list(b.collections):
            collection.unassign(b)
        self.collection.assign(b)
        return b

    def rotation(self, name, source, parent, *, scale=False):
        """Return an output whose local rotation uses orthogonalized X, then Y."""
        identity = Matrix.Identity(4)
        qr = self.bone("MCH.QR." + name, identity)
        dst = self.bone("MCH.Relative." + name, parent.matrix.copy(), parent)
        output = self.bone("MCH.Scale." + name, parent.matrix.copy(), dst) if scale else None
        self.frames.append((source.name, parent.name, qr.name, dst.name, output.name if scale else None))
        return output if scale else dst

    def configure(self, rig):
        for source, parent, qr, dst, output in self.frames:
            for name, mode in ((qr, 'XBONE_FRAME'), (output, 'XBONE_SCALE')):
                if name:
                    c = rig.pose.bones[name].constraints.new('COPY_TRANSFORMS')
                    c.target, c.subtarget = rig, source
                    c.target_space = 'CUSTOM'
                    c.space_object, c.space_subtarget = rig, parent
                    c.owner_space = 'LOCAL' if name == output else 'POSE'
                    c.mix_mode = mode
            c = rig.pose.bones[dst].constraints.new('COPY_TRANSFORMS')
            c.target, c.subtarget = rig, qr
            c.owner_space, c.target_space = 'LOCAL', 'POSE'
