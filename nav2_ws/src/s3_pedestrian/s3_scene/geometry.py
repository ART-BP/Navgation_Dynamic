"""Batch static geometry into a small number of Gazebo visuals, one per finish."""

from collections import defaultdict
from math import cos, dist, pi, sin
from struct import pack
from xml.etree.ElementTree import SubElement as add


def unit(v):
    length = dist(v, (0, 0, 0))
    return tuple(c / length for c in v)


def cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])


class Mesh:
    def __init__(self):
        self.data = defaultdict(bytearray)

    def face(self, color, vertices):
        a, b, c = vertices[:3]
        normal = unit(cross([j-i for i, j in zip(a, b)], [j-i for i, j in zip(a, c)]))
        for i in range(1, len(vertices) - 1):
            self.data[color].extend(pack('<12fH', *normal, *a, *vertices[i], *vertices[i+1], 0))

    def solid(self, color, bottom, top):
        self.face(color, bottom[::-1])
        self.face(color, top)
        for i in range(len(top)):
            self.face(color, (bottom[i-1], bottom[i], top[i], top[i-1]))

    def box(self, color, x, y, z, width, depth, height, bevel=0, yaw=0):
        a, b, r = width / 2, depth / 2, bevel
        if r:
            points = [(-a+r, -b), (a-r, -b), (a, -b+r), (a, b-r),
                      (a-r, b), (-a+r, b), (-a, b-r), (-a, -b+r)]
        else:
            points = [(-a, -b), (a, -b), (a, b), (-a, b)]

        def ring(h):
            return [(x + u*cos(yaw) - v*sin(yaw), y + v*cos(yaw) + u*sin(yaw), h)
                    for u, v in points]

        self.solid(color, ring(z-height/2), ring(z+height/2))

    def rod(self, color, start, end, radius, sides=12):
        axis = unit(tuple(b-a for a, b in zip(start, end)))
        u = unit(cross(axis, (1, 0, 0) if abs(axis[0]) < 0.9 else (0, 1, 0)))
        v = cross(axis, u)

        def ring(center):
            points = []
            for i in range(sides):
                a = 2 * pi * i / sides
                points.append(tuple(c + radius * (cos(a)*j + sin(a)*k)
                                    for c, j, k in zip(center, u, v)))
            return points

        self.solid(color, ring(start), ring(end))

    def write(self, link, folder, name):
        for color, triangles in self.data.items():
            filename = folder / f'{name}_{color}.stl'
            filename.write_bytes(pack('<80sI', b'S3 warehouse', len(triangles) // 50) + triangles)
            visual = add(link, 'visual', name=f'{name}_{color}')
            mesh = add(add(visual, 'geometry'), 'mesh')
            add(mesh, 'uri').text = filename.as_uri()
            material = add(visual, 'material')
            # Convert sRGB swatches to linear reflectance for Ogre's fixed-function lighting.
            rgb = [pow(c / 255, 1.6) for c in bytes.fromhex(color)]
            value = ' '.join(f'{c:.4f}' for c in rgb) + ' 1'
            for key in ('ambient', 'diffuse'):
                add(material, key).text = value
            add(material, 'specular').text = '0.09 0.09 0.09 1'
