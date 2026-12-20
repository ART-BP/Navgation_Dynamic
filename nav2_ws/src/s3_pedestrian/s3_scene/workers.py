"""Native Gazebo walking actors, synchronized with ray-visible collision bodies."""

from math import cos, pi, sin
from xml.etree import ElementTree as ET
from xml.etree.ElementTree import SubElement as add

from . import JACKETS
from .geometry import cross, unit


# x_min, y_min, x_max, y_max, turn radius, signed m/s, initial fraction
# Workers sharing a loop keep a half-lap gap. Adjacent loops have separate walking lanes.
ROUTES = [
    (-3.2, 2.05, 3.2, 3.30, .60, 1.10, .08),
    (-6.0, -2.85, 6.0, -1.15, .80, -1.24, .67),
    (-6.4, 4.10, -3.2, 9.12, .66, .91, .41),
    (3.2, 4.10, 6.4, 9.12, .68, -1.03, .13),
    (-10.20, -5.90, -8.95, 8.1, .60, 1.18, .24),
    (8.95, -5.90, 10.20, 8.1, .60, -.99, .37),
    (-7.6, -6.75, -1.8, -4.05, .78, -.87, .76),
    (1.8, -6.75, 7.6, -4.05, .78, .96, .92),
    (-3.2, 2.05, 3.2, 3.30, .60, 1.10, .58),
    (-6.0, -2.85, 6.0, -1.15, .80, -1.24, .17),
]
RADIUS = 0.25


def duration(route):
    x0, y0, x1, y1, r, speed, _ = route
    return (2 * (x1 - x0 + y1 - y0 - 4 * r) + 2 * pi * r) / abs(speed)


def workwear():
    """Bind a hard hat and boots to the stock walking skeleton in its rest pose."""
    root = ET.parse('/usr/share/gazebo-11/media/models/walk.dae')
    ET.register_namespace('', 'http://www.collada.org/2005/11/COLLADASchema')
    mesh = root.find('.//{*}geometry/{*}mesh')
    positions, normals = mesh.findall('{*}source')[:2]
    weights = root.find('.//{*}vertex_weights')
    bones = root.find('.//{*}skin/{*}source/{*}Name_array').text.split()
    vertex_count = int(weights.get('count'))
    points, directions, joints = [], [], []

    def shell(bone, material, center, profile):
        # Each ring specifies (height, half-width, half-depth, fore-aft offset).
        rings = [[(center + w*cos(i*pi/10), offset + d*sin(i*pi/10), z)
                  for i in range(20)] for z, w, d, offset in profile]
        faces = []
        for low, high in zip(rings, rings[1:]):
            for i in range(20):
                faces.extend([(low[i-1], low[i], high[i]), (low[i-1], high[i], high[i-1])])
        for ring in (rings[0][::-1], rings[-1]):
            faces.extend((ring[0], ring[i], ring[i+1]) for i in range(1, 19))
        poly = mesh.find(f"{{*}}polylist[@material='{material}']")
        indices = []
        for a, b, c in faces:
            normal = unit(cross([j-i for i, j in zip(a, b)], [j-i for i, j in zip(a, c)]))
            for point in (a, b, c):
                index = vertex_count + len(joints)
                indices.append(f'{index} {index} 0')
                points.extend(point)
                directions.extend(normal)
                joints.append(f'{bones.index(bone)} 0')  # first skin weight is 1.0
        poly.set('count', str(int(poly.get('count')) + len(faces)))
        poly.find('{*}vcount').text += ' 3' * len(faces)
        poly.find('{*}p').text += ' ' + ' '.join(indices)

    shell('Head', 'eyes-white', 0, [
        (.78, .106, .144, -.024), (.795, .106, .144, -.024),
        (.80, .096, .114, 0), (.84, .088, .103, 0), (.875, .061, .075, 0),
        (.888, .035, .052, 0)])
    for joint, x in [('LeftFoot', .070), ('RightFoot', -.070)]:
        shell(joint, 'jeans-blue', x, [
            (-.867, .068, .149, -.066), (-.823, .068, .15, -.066),
            (-.789, .065, .143, -.066), (-.758, .058, .085, -.014),
            (-.711, .054, .069, 0)])
    for source, values in ((positions, points), (normals, directions)):
        floats = source.find('{*}float_array')
        floats.text += ' ' + ' '.join(f'{v:.7f}' for v in values)
        floats.set('count', str(int(floats.get('count')) + len(values)))
        source.find('.//{*}accessor').set('count', str(vertex_count + len(joints)))
    weights.set('count', str(vertex_count + len(joints)))
    weights.find('{*}vcount').text += ' 1' * len(joints)
    weights.find('{*}v').text += ' ' + ' '.join(joints)
    return ET.tostring(root.getroot(), encoding='unicode')


def populate(world, folder, people):
    if not 0 <= people <= len(ROUTES):
        raise ValueError(f'people must be between 0 and {len(ROUTES)}')
    if not people:
        return
    # Use the installed Gazebo Classic 11 mesh and motion capture, without a model download.
    skin = workwear()
    for i, route in enumerate(ROUTES[:people], 1):
        jacket = JACKETS[i-1]
        mesh = folder / f'worker_{i}.dae'
        mesh.write_text(skin.replace('0.09837106 0.254824 0.07500499', jacket)
                        .replace('0.05706184 0.09248417 0.3508265', '0.045 0.074 0.13'))
        actor = add(world, 'actor', name=f'worker_{i}')
        add(actor, 'pose').text = f'{route[0]} {route[1]} 1.01 1.570796 0 1.570796'
        add(add(actor, 'skin'), 'filename').text = mesh.as_uri()
        walking = add(actor, 'animation', name='walking')
        add(walking, 'filename').text = mesh.as_uri()
        script = add(actor, 'script')
        add(script, 'loop').text = 'true'
        add(script, 'auto_start').text = 'false'

    # The first body hosts a single plugin, clock, publisher and set of reset services.
    for i, route in enumerate(ROUTES[:people], 1):
        model = add(world, 'model', name=f'pedestrian_{i}')
        add(model, 'pose').text = f'{route[0]} {route[1]} 0 0 0 0'
        link = add(model, 'link', name='pedestrian')
        add(link, 'gravity').text = 'false'
        add(link, 'kinematic').text = 'true'
        collision = add(link, 'collision', name='body')
        add(collision, 'pose').text = '0 0 0.86 0 0 0'
        cylinder = add(add(collision, 'geometry'), 'cylinder')
        add(cylinder, 'radius').text = str(RADIUS)
        add(cylinder, 'length').text = '1.70'
        if i == 1:
            plugin = add(model, 'plugin', name='s3_crossing', filename='libs3_crossing.so')
        x0, y0, x1, y1, r, speed, phase = route
        path = add(plugin, 'route')
        add(path, 'id').text = str(i)
        add(path, 'origin').text = f'{x0} {y0} 0'
        add(path, 'size').text = f'{x1 - x0} {y1 - y0} 0'
        add(path, 'turn_radius').text = str(r)
        add(path, 'speed').text = str(speed)
        add(path, 'phase').text = str(phase)
