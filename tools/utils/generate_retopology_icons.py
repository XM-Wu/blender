# SPDX-License-Identifier: GPL-2.0-or-later
"""Draw the Retopology toolbar artwork in Blender's VCO triangle format."""
from math import cos, hypot, pi, sin
from pathlib import Path

BLUE = (76, 155, 248, 255)
FILL = (41, 97, 174, 255)
LIGHT = (212, 232, 255, 255)
GOLD = (255, 192, 94, 255)
DARK = (41, 52, 70, 255)


class Icon:
    def __init__(self):
        self.coords = bytearray()
        self.colors = bytearray()

    def polygon(self, points, color):
        # Convex polygons, drawn in painter's order on a 32-unit square.
        pts = [(round(x * 8), round(y * 8)) for x, y in points]
        a = pts[0]
        for b, c in zip(pts[1:], pts[2:]):
            area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
            if area:
                for p in ((a, b, c) if area > 0 else (a, c, b)):
                    self.coords.extend(p)
                    self.colors.extend(color)

    def stroke(self, points, color=LIGHT, width=1.6):
        for (x, y), (u, v) in zip(points, points[1:]):
            scale = width / (2 * hypot(u - x, v - y))
            dx, dy = (y - v) * scale, (u - x) * scale
            self.polygon([(x + dx, y + dy), (u + dx, v + dy),
                          (u - dx, v - dy), (x - dx, y - dy)], color)

    def node(self, x, y, color=GOLD, radius=1.8):
        self.polygon([(x + radius*cos(i*pi/6), y + radius*sin(i*pi/6)) for i in range(12)], color)

    def loop(self, y, width, color):
        self.stroke([(16 + width*cos(i*pi/12), y + 3.4*sin(i*pi/12)) for i in range(25)], color, 1.8)

    def tile(self, points):
        self.polygon(points, FILL)
        self.stroke([*points, points[0]], BLUE)


def polypen(i):
    i.tile([(3, 5), (15, 4), (21, 12), (8, 14)])
    i.polygon([(10, 9), (13, 16), (17, 12)], GOLD)
    i.polygon([(13, 16), (24, 28), (28, 24), (17, 12)], LIGHT)
    i.stroke([(16, 15), (25, 25)], BLUE, 1.2)
    i.node(4, 5)


def contours(i):
    i.stroke([(6, 8), (8, 24)], BLUE)
    i.stroke([(26, 8), (24, 24)], BLUE)
    for y, w, c in [(8, 10, BLUE), (16, 9, GOLD), (24, 8, LIGHT)]:
        i.loop(y, w, c)


def polystrips(i):
    left = [(3, 6), (9, 8), (12, 15), (17, 23), (25, 26)]
    right = [(6, 2), (14, 4), (18, 11), (23, 18), (29, 21)]
    for n in range(4):
        i.tile([left[n], right[n], right[n+1], left[n+1]])
    i.stroke([((a+c)/2, (b+d)/2) for (a,b),(c,d) in zip(left,right)], LIGHT, 1.2)
    i.node(15, 13)


def strokes(i):
    low = [(3, 7), (10, 10), (19, 9), (27, 13)]
    high = [(5, 16), (12, 19), (21, 18), (29, 22)]
    for a,b in zip(low, high):
        i.stroke([a,b], BLUE, 1.4)
    i.stroke(low, LIGHT, 2.1)
    i.stroke(high, GOLD, 2.1)
    i.stroke([(12, 25), (20, 24), (25, 27)], BLUE)


def patches(i):
    def pt(x, y):
        return (3 + 7*x + y, 4 + x + 7*y)
    for y in range(3):
        for x in range(3):
            pts = [pt(x,y), pt(x+1,y), pt(x+1,y+1), pt(x,y+1)]
            i.tile(pts)
            if x == y == 1:
                i.polygon(pts, GOLD)
                i.stroke([*pts,pts[0]], LIGHT, 1.2)


def loops(i):
    i.tile([(3, 8), (24, 7), (28, 22), (8, 26)])
    i.stroke([(5.5,17), (26,14.5)], BLUE)
    i.stroke([(13,7.5), (15.3,15.6), (18,24)], GOLD, 3)
    i.node(15.3,15.6,LIGHT,1.5)


def knife(i):
    i.tile([(3, 6), (17, 4), (21, 16), (7, 19)])
    i.stroke([(5, 5), (17, 14)], GOLD, 1.4)
    i.polygon([(11, 9), (15, 17), (20, 22), (23, 19), (18, 13)], LIGHT)
    i.polygon([(19, 22), (25, 29), (29, 25), (23, 18)], BLUE)
    i.stroke([(19, 21), (23, 18)], DARK, 1.5)


def select(i):
    for a,b in [((3,16),(3,26)),((3,26),(13,26)),((21,26),(26,26)),
                ((26,26),(26,20)),((3,9),(3,4)),((3,4),(12,4))]:
        i.stroke([a,b], BLUE, 2.0)
    i.polygon([(11, 21), (13, 6), (18, 11), (26, 12)], LIGHT)
    i.stroke([(17,12),(22,5)], GOLD, 2.6)


def tweak(i):
    for a,b in [((3,5),(12,9)),((12,9),(24,5)),((3,16),(12,9)),((12,9),(19,19))]:
        i.stroke([a,b], BLUE, 1.9)
    i.node(12,9,LIGHT)
    i.stroke([(14,12),(24,23)], GOLD, 2.8)
    i.polygon([(18,24),(28,27),(26,17)], GOLD)


def relax(i):
    for path,c in [
        ([(3,8),(10,11),(19,9),(28,12)], BLUE),
        ([(3,15),(11,17),(20,16),(28,18)], LIGHT),
        ([(4,23),(12,24),(20,23),(28,25)], BLUE),
    ]:
        i.stroke(path,c,1.9)
    for a,b in [((10,11),(12,24)),((19,9),(20,23))]:
        i.stroke([a,b], BLUE, 1.3)
    i.node(11,17)
    i.node(20,16)


if __name__ == "__main__":
    dest = Path(__file__).resolve().parents[2] / "release/datafiles/icons"
    for draw in (polypen, contours, polystrips, strokes, patches, loops, knife, select, tweak, relax):
        icon = Icon()
        draw(icon)
        (dest / ("ops.retopology." + draw.__name__ + ".dat")).write_bytes(
            b"VCO\0" + bytes((255,255,0,0)) + icon.coords + icon.colors)
