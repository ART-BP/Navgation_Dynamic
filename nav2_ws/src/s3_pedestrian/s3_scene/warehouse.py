"""Build the warehouse world and a co-registered, static-only map for Nav2."""

from math import pi
from random import Random
from xml.etree import ElementTree as ET
from xml.etree.ElementTree import SubElement as add

import yaml

from .geometry import Mesh
from .workers import populate


WHITE, YELLOW, INK = 'F5F5EC', 'FFC431', '23374A'
BLUE, ORANGE, SILVER = '235383', 'EC6821', '98AAB4'
WOOD, TAN = 'A57B4C', 'D4A66E'
RESOLUTION = .05
WIDTH, HEIGHT = 540, 420


def digit(mesh, value, x, y, z, scale):
    # Seven-segment bay numbers, painted on the floor facing the entrance.
    for i in ('012456', '25', '02346', '02356', '1235', '01356')[value]:
        dx, dy, w, d = [(0, 1, 1, .15), (-.5, .5, .15, 1), (.5, .5, .15, 1),
                        (0, 0, 1, .15), (-.5, -.5, .15, 1), (.5, -.5, .15, 1),
                        (0, -1, 1, .15)][int(i)]
        mesh.box(WHITE, x + dx*scale, y + dy*scale, z, w*scale, d*scale, .004)


class Warehouse:
    def __init__(self):
        self.mesh = Mesh()
        self.box = self.mesh.box
        self.rod = self.mesh.rod
        self.blocks = []
        self.rng = Random(34)
        self.structure()
        self.markings()
        for side in (-1, 1):
            for x in (1.6, 4.8, 8.0, 11.2):
                self.rack(side*x)
            self.packing_station(4.7*side)
        for bay, x in enumerate((-10, -5, 0, 5, 10), 1):
            self.dock(x, bay)

    def structure(self):
        b = self.box
        b('ABB7BC', 0, 0, -.055, 26.5, 20.5, .10)
        # Floor expansion joints, continuous exterior walls and two-tone kick plates.
        for x in range(-12, 13, 3):
            b('8E9EA6', x, 0, -.002, .018, 20, .004)
        for y in range(-9, 10, 3):
            b('8E9EA6', 0, y, -.002, 26, .018, .004)
        for s in (-1, 1):
            for x, y, w, d in [(s*13, 0, .20, 20.2), (0, s*10, 26, .20)]:
                self.blocks.append((x, y, w, d, 3.2))
                for color, z, h in [(BLUE, .47, .94), (ORANGE, .98, .08), ('D6DEE0', 2.11, 2.18)]:
                    b(color, x, y, z, w, d, h)
            for x in range(-12, 13, 3):
                b(SILVER, x, s*9.87, 1.60, .125, .06, 3.2)
            # Opaque partition. Three openings lead to the picking aisles.
            for lo, hi in ((.95, 8.35), (10.8, 12.9)):
                x, w = (lo+hi)*s/2, hi-lo
                self.blocks.append((x, 1.2, w, .25, 2.45))
                b('D7E0DF', x, 1.2, 1.225, w, .25, 2.45)
                for z, h, color in ((.16, .32, INK), (1.06, .13, BLUE), (2.42, .08, BLUE)):
                    b(color, x, 1.2, z, w, .27, h)
                for edge in (lo, hi):
                    u = s * (edge + (.06 if edge == lo else -.06))
                    b(INK, u, 1.2, 1.23, .133, .28, 2.46)
                    for k in range(4):
                        b(YELLOW, u, 1.2, .16 + k*.28, .14, .29, .14)
        for x in (-9.575, 0, 9.575):
            w = 1.9 if x == 0 else 2.45
            b(BLUE, x, 1.2, 2.47, w+.23, .29, .22)
            b('25D8B0', x, 1.2, 2.48, .39, .31, .07)

    def markings(self):
        b = self.box
        # Teal pedestrian lanes, stop lines, zebra strips and forklift travel arrows.
        for y, width in ((2.675, 1.76), (-2, 2.10)):
            b('4A9290', 0, y, -.005, 25.7, width, .026)
            for s in (-1, 1):
                b(WHITE, 0, y+width/2*s, .007, 25.7, .05, .010)
            for x in (-9.575, 0, 9.575):
                for i in range(-3, 4):
                    b(WHITE, x+i*.27, y, .008, .13, width-.10, .012)
        for x in (-9.575, 0, 9.575):
            for s in (-1, 1):
                b(YELLOW, x+s*.95, -.1, .003, .07, 1.6, .005)
                b(YELLOW, x+s*.95, -3.78, .003, .07, 1.39, .005)
                b(WHITE, x+s*.135, -3.63, .007, .39, .085, .004, yaw=-s*pi/4)
            b(WHITE, x, -3.88, .007, .082, .52, .004)
            b(YELLOW, x, .68, .004, 1.92, .09, .004)
        for aisle, x in enumerate((-6.4, -3.2, 0, 3.2, 6.4), 1):
            for side in (-1, 1):
                b(YELLOW, x+side*.84, 6.55, .004, .054, 4.05, .005)
            b(BLUE, x, 4.19, .004, .97, .65, .006, .06)
            digit(self.mesh, 0, x-.155, 4.19, .01, .20)
            digit(self.mesh, aisle, x+.155, 4.19, .01, .20)

    def parcel(self, x, y, bottom, w, d, h):
        b = self.box
        color = self.rng.choice((TAN, 'BB8651', 'E2BF8F', 'C99960', 'CEAE7E'))
        b(color, x, y, bottom+h/2, w, d, h)
        b('E7C895', x, y, bottom+h+.002, .065, d, .005)
        for s in (-1, 1):
            b(WHITE, x+s*w/2, y-d*.14, bottom+.55*h, .007, .16, .11)
            b(INK, x+s*(w/2+.005), y-d*.14, bottom+.55*h, .005, .095, .036)

    def rack(self, x):
        b = self.box
        self.blocks.append((x, 6.55, 1.16, 3.6, 2.74))
        for side in (-1, 1):
            post = x + side*.53
            for y in (4.8, 6.55, 8.3):
                b(BLUE, post, y, 1.36, .09, .095, 2.72)
                b(YELLOW, post, y, .18, .10, .10, .36)
            for z in (.22, 1.11, 2.0):
                b(ORANGE, post, 6.55, z, .085, 3.56, .112)
                for y in (5.68, 7.42):
                    b(WHITE, post+.045*side, y, z, .012, .21, .065)
        for y in (4.8, 8.3):
            for k in range(3):
                h = .28 + .79*k
                self.rod(BLUE, (x-.5, y, h), (x+.5, y, h+.76), .027, 6)
                self.rod(BLUE, (x+.5, y, h), (x-.5, y, h+.76), .027, 6)
        for z in (.22, 1.11, 2.0):
            b(SILVER, x, 6.55, z+.016, 1.05, 3.46, .06)
            for y in (5.68, 7.42):
                if self.rng.random() < .12:
                    continue
                b(WOOD, x, y, z+.093, .96, 1.54, .075)
                for row in (-1, 1):
                    for col in (-1, 1):
                        self.parcel(x+col*.236, y+row*.375, z+.132, .456, .718,
                                    self.rng.choice((.39, .48, .55)))

    def packing_station(self, x):
        b = self.box
        self.blocks.append((x, -5.4, 4.4, 1.0, 1.1))
        for y in (-5.82, -4.98):
            b(BLUE, x, y, .84, 4.4, .145, .18)
            for dx in (-2.05, 0, 2.05):
                b(INK, x+dx, y, .42, .12, .14, .84)
                b(YELLOW, x+dx, y, .14, .135, .15, .28)
        for i in range(-18, 19):
            a = x + i*.117
            self.rod(SILVER, (a, -5.79, .90), (a, -5.01, .90), .05, 8)
        for dx in (-1.7, -.98, .4, 1.55):
            self.parcel(x+dx, -5.4, .95, .59, .62, .41)
        b(ORANGE, x, -5.4, .37, 4.35, .88, .12)

    def dock(self, x, index):
        b = self.box
        for s in (-1, 1):
            b(INK, x+1.77*s, -9.84, 1.48, .17, .11, 2.96)
            b(YELLOW, x+1.77*s, -8.41, .005, .085, 2.9, .006)
            for k in range(4):
                b(YELLOW, x+1.77*s, -9.77, .24+k*.32, .18, .035, .16)
        b(INK, x, -9.84, 2.95, 3.68, .11, .24)
        for k in range(14):
            b(SILVER, x, -9.84, .1 + k*.2, 3.36, .09, .185)
        for u in (-1.04, 0, 1.04):
            b('305266', x+u, -9.77, 1.54, .72, .06, .305, .02)
        b(INK, x, -7.46, .004, 1.3, .82, .006, .055)
        digit(self.mesh, 0, x-.2, -7.46, .01, .26)
        digit(self.mesh, index, x+.2, -7.46, .01, .26)
        if index == 3:
            return
        for u in (-.81, .81):
            if index % 2 == 0 and u > 0:
                continue
            a = x+u
            self.blocks.append((a, -8.86, 1.34, 1.16, 1.17))
            for dx in (-.52, 0, .52):
                b(WOOD, a+dx, -8.86, .07, .14, 1.16, .14)
            b(TAN, a, -8.86, .15, 1.34, 1.16, .06)
            for dx in (-.32, .32):
                for k in range(2):
                    self.parcel(a+dx, -8.86, .18+k*.49, .624, 1.09, .48)

    def write_map(self, folder):
        # Rasterize the exact same obstacle footprints used for Gazebo collisions.
        grid = bytearray([254]) * WIDTH * HEIGHT
        for x, y, w, d, _ in self.blocks:
            left = round(WIDTH/2 + (x-w/2)/RESOLUTION)
            right = round(WIDTH/2 + (x+w/2)/RESOLUTION)
            top = round(HEIGHT/2 - (y+d/2)/RESOLUTION)
            bottom = round(HEIGHT/2 - (y-d/2)/RESOLUTION)
            for row in range(top, bottom):
                grid[row*WIDTH+left:row*WIDTH+right] = bytes(right-left)
        (folder / 'warehouse.pgm').write_bytes(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode() + grid)
        (folder / 'warehouse.yaml').write_text(yaml.safe_dump(dict(
            image='warehouse.pgm', mode='trinary', resolution=RESOLUTION,
            origin=[-WIDTH*RESOLUTION/2, -HEIGHT*RESOLUTION/2, 0.0],
            negate=0, occupied_thresh=.65, free_thresh=.196)))

    def write(self, folder, people):
        sdf = ET.Element('sdf', version='1.6')
        world = add(sdf, 'world', name='warehouse')
        scene = add(world, 'scene')
        add(scene, 'ambient').text = '0.53 0.55 0.59 1'
        add(scene, 'background').text = '0.16 0.2 0.25 1'
        add(scene, 'grid').text = 'false'
        light = add(world, 'light', name='roof_light', type='directional')
        add(light, 'direction').text = '-0.38 0.44 -0.86'
        add(light, 'cast_shadows').text = 'true'
        add(light, 'diffuse').text = '0.78 0.76 0.72 1'
        add(light, 'specular').text = '0.20 0.20 0.22 1'
        camera = add(add(world, 'gui'), 'camera', name='overview')
        add(camera, 'pose').text = '0 -16 27 0 1.08 1.570796'
        model = add(world, 'model', name='warehouse_building')
        add(model, 'static').text = 'true'
        link = add(model, 'link', name='structure')
        self.mesh.write(link, folder, 'building')
        floor = add(link, 'collision', name='floor')
        plane = add(add(floor, 'geometry'), 'plane')
        add(plane, 'normal').text = '0 0 1'
        add(plane, 'size').text = '27 21'
        for i, (x, y, w, d, h) in enumerate(self.blocks):
            obstacle = add(link, 'collision', name=f'fixed_{i}')
            add(obstacle, 'pose').text = f'{x} {y} {h/2} 0 0 0'
            add(add(add(obstacle, 'geometry'), 'box'), 'size').text = f'{w} {d} {h}'
        populate(world, folder, people)
        ET.ElementTree(sdf).write(folder / 'warehouse.world')
        self.write_map(folder)
