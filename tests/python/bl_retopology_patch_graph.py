# SPDX-License-Identifier: GPL-2.0-or-later
from mathutils import Vector

from retopology_patch_graph import discover, patch_key


def curves(vertices, edges):
    return {i: {"nodes": (a, b), "points": [(*vertices[a], 0), (*vertices[b], 0)], "divisions": 3}
            for i, (a, b) in enumerate(edges)}


def found(lines):
    return {patch_key(sides) for sides in discover(lines, normal=lambda _: Vector((0, 0, 1)))}


coords = [(0, 0), (1, 0), (2, 0), (0, 1), (1, 1), (2, 1), (.8, .5)]
grid = curves(coords, [(0, 1), (1, 4), (4, 3), (3, 0), (1, 2), (2, 5), (5, 4)])
assert found(grid) == {(0, 1, 2, 3), (1, 4, 5, 6)}
# A tightly folded fitted divider doubles back near each end. Its endpoint
# tangents make the dense graph choose only the outer cycle, although the
# generated six-segment guide bounds two clear quad regions.
from retopology_patch_graph import refine_regions
creased = {k:dict(line, divisions=6) for k,line in grid.items()}
creased[1] = dict(creased[1], points=[(1,0,0),(1,-.03,0),(1,.5,0),(1,1.03,0),(1,1,0)])
outer = discover(creased, normal=lambda _: Vector((0,0,1)))
assert len(outer) == 1 and 1 not in dict(outer[0])
legacy = [dict(sides=outer[0], pattern=2, enabled=False)]
fixed = refine_regions(creased, legacy)
assert {patch_key(p['sides']) for p in fixed} == found(grid)
assert all(p['pattern']==2 and not p['enabled'] for p in fixed)
assert dict(fixed[0]['sides'])[1] != dict(fixed[1]['sides'])[1]
assert refine_regions(creased,fixed) == fixed
# A path outside the parent joins its corners but cannot subdivide its interior.
outside = {k:dict(line) for k,line in grid.items() if k in (0,1,2,3)}
outside[8] = dict(nodes=(0,3),points=[(0,0,0),(-1,.5,0),(0,1,0)],divisions=4)
square = [dict(sides=[(k,False) for k in range(4)],enabled=True,pattern=0)]
assert refine_regions(outside,square)==square

# An unfinished stroke inside a patch must not erase the patch.
grid[7] = {"nodes": (4, 6), "points": [(1, 1, 0), (.8, .5, 0)]}
assert found(grid) == {(0, 1, 2, 3), (1, 4, 5, 6)}
# Reversing the shared edge in the drawing data does not change patch identity.
grid[1]["nodes"] = grid[1]["nodes"][::-1]
grid[1]["points"].reverse()
assert found(grid) == {(0, 1, 2, 3), (1, 4, 5, 6)}
a, b = (0, 0, 0), (2, 0, 0)
lens = {0: {"nodes": (0, 1), "points": [a, (1, .5, 0), b]}, 1: {"nodes": (0, 1), "points": [a, (1, -.5, 0), b]}}
assert found(lens) == {(0, 1)}
lens[2] = {"nodes": (0, 1), "points": [a, b]}
assert found(lens) == {(0, 2), (1, 2)}
assert discover({0: lens[0]}) == []
assert discover(curves([(0, 0), (1, 1), (0, 1), (1, 0)], [(0, 1), (1, 2), (2, 3), (3, 0)])) == []
# Correct circuits without a viewport and after an out-of-plane rotation.
for line in grid.values():
    line["points"] = [(x, 0, y) for x, y, _ in line["points"]]
assert {patch_key(p) for p in discover(grid)} == {(0, 1, 2, 3), (1, 4, 5, 6)}
print("PASS: Patch graph lenses, shared boundaries, dangling strokes, self intersections, and view independence")


from retopology_patch_lines import close_line, intersect_lines, join_lines, split_line


class Plane:
    screen = staticmethod(lambda co: co.xy)
    project = staticmethod(lambda co: co.copy())
    visible = staticmethod(lambda co: True)
    hit = staticmethod(lambda xy: Vector((*xy, 0)))


draft = dict(next_node=2, next_line=1, lines={
    "1": dict(nodes=["1", "2"], points=[(0, 0, 0), (1, 1, 0), (2, 0, 0)], divisions=6)})
close_line(draft, "1", Plane())
assert len(discover(draft["lines"])) == 1
split_line(draft, "1", .5)
assert len(discover(draft["lines"])[0]) == 3
join_lines(draft, "1", "3")
assert len(discover(draft["lines"])[0]) == 2
draft = dict(next_node=4, next_line=2, lines={
    "1": dict(nodes=["1", "2"], points=[(0, 0, 0), (1, 1, 0), (2, 2, 0)], divisions=2, verts=[10, 11, 12]),
    "2": dict(nodes=["3", "4"], points=[(0, 2, 0), (2, 0, 0)], divisions=8)})
node = intersect_lines(draft, "1", "2", Plane())
assert all(node in line["nodes"] for line in draft["lines"].values())
assert {tuple(line["verts"]) for line in draft["lines"].values() if "verts" in line} == {(10, 11), (11, 12)}
assert len(draft["lines"]) == 4
print("PASS: Patch drafts close, split, weld and intersect without losing geometry-line bindings")

# Older drafts can omit a closed adjacent region entirely rather than storing
# its union with a neighbor. Recover it, keeping the saved neighbor disabled.
from retopology_patch_graph import resolve_regions
left = {0: dict(nodes=(0,1),points=[(0,0,0),(1,0,0)]),
        1: dict(nodes=(1,2),points=[(1,0,0),(1,1,0)]),
        2: dict(nodes=(2,3),points=[(1,1,0),(0,1,0)]),
        3: dict(nodes=(3,0),points=[(0,1,0),(0,0,0)])}
first = dict(sides=[(k,False) for k in left],enabled=False,pattern=3)
extra = {4:dict(nodes=(1,4),points=[(1,0,0),(2,0,0)]),
         5:dict(nodes=(4,5),points=[(2,0,0),(2,1,0)]),
         6:dict(nodes=(5,2),points=[(2,1,0),(1,1,0)])}
assert resolve_regions({**left,4:extra[4]},[first])==[first]
recovered = resolve_regions({**left,**extra},[first])
assert recovered[0]==first and len(recovered)==2
assert patch_key(recovered[1]['sides'])==(1,4,5,6) and recovered[1]['enabled']
assert dict(recovered[1]['sides'])[1]
assert resolve_regions({**left,**extra},recovered)==recovered

# Both dividers initially follow the mirror seam at X=0. Their dense endpoint
# tangents lose every region, but the first actual division leaves the seam.
strip = curves([(x, y) for x in range(2) for y in range(4)],
               [(0, 1), (1, 2), (2, 3), (4, 5), (5, 6), (6, 7), (0, 4), (1, 5), (2, 6), (3, 7)])
for y in (1, 2):
    strip[6 + y]["points"] = [(0, y, 0), (0, y + .03, 0), (.1, y, 0), (1, y, 0)]
assert not found(strip)
regions = resolve_regions(strip, [], normal=lambda _: Vector((0, 0, 1)))
assert sorted(patch_key(p["sides"]) for p in regions) == [(0, 3, 6, 7), (1, 4, 7, 8), (2, 5, 8, 9)]
for divider in (7, 8):
    assert sorted(rev for p in regions for k, rev in p["sides"] if k == divider) == [False, True]

# A different component already has a disabled region. It must neither
# suppress recovery nor get a second copy of its perimeter.
island = {k + 10: dict(line, nodes=[n + 10 for n in line["nodes"]],
                       points=[(x + 3, y, z) for x, y, z in line["points"]]) for k, line in left.items()}
disabled = dict(sides=[(k, False) for k in island], enabled=False, pattern=2)
mixed = resolve_regions({**island, **strip}, [disabled], normal=lambda _: Vector((0, 0, 1)))
assert mixed == [disabled, *regions]

# A crossing that survives subdivision must still prevent filling the outline.
crossed = curves([(0, 0), (1, 1), (0, 1), (2, 0)], [(0, 1), (1, 2), (2, 3), (3, 0)])
crossed[0]["points"].insert(1, (0, .03, 0))
assert resolve_regions(crossed, [], normal=lambda _: Vector((0, 0, 1))) == []
print("PASS: Patch graph recovers adjacent regions at a mirror seam and rejects crossed outlines")
