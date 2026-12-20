"""Detailed warehouse bodywork, retaining rect_omni's collisions, lidar and drive."""

from math import cos, pi, sin

from .geometry import Mesh


def dress_robot(robot, folder):
    base = robot.find(".//link[@name='base_link']")
    laser = robot.find(".//link[@name='laser_link']")
    for link in (base, laser):
        for visual in link.findall('visual'):
            link.remove(visual)
    # Keep scan data visible in RViz without a solid fan obscuring the Gazebo model.
    laser.find('sensor/visualize').text = 'false'
    shell, dark, rubber, steel = 'F1F4F4', '182534', '10161D', '83949E'
    orange, cyan, red = 'F47C14', '12E8F4', 'EB3024'
    m = Mesh()
    box, rod = m.box, m.rod
    # Protective bumpers, two-tone chamfered housing, load deck and four tie-down rails.
    box(dark, 0, 0, -.016, .78, .34, .20, .045)
    box(rubber, 0, 0, .045, .80, .50, .038, .057)
    box(orange, 0, 0, .073, .794, .494, .026, .055)
    box(shell, 0, 0, .122, .78, .484, .074, .055)
    box(dark, 0, 0, .164, .735, .446, .018, .044)
    box(steel, 0, 0, .178, .685, .404, .012, .036)
    for side in (-1, 1):
        for y in (.122, .174):
            box(rubber, 0, side*y, .19, .56, .033, .015, .006)
        box(dark, 0, .244*side, .123, .265, .006, .047, .002)
        for i in range(-5, 6):
            box(steel, i*.021, .248*side, .123, .008, .004, .028)
        for x in (-.27, .27):
            box(cyan, x, side*.243, .123, .078, .005, .018)
        for end in (-1, 1):
            box(rubber, .386*end, .124*side, -.015, .022, .085, .085, .010)
            box(cyan if end == 1 else red, .391*end, side*.122, .12, .006, .094, .025)
            rod(dark, (.304*end, .14*side, .182), (.304*end, .14*side, .19), .009)
            # Mecanum rollers are visual. Motion still comes from PlanarMove.
            x, y, z = .242*end, .206*side, -.049
            rod(rubber, (x, y-.034, z), (x, y+.034, z), .081, 32)
            rod(steel, (x, y+.034*side, z), (x, y+.04*side, z), .053, 24)
            rod(orange, (x, y+.04*side, z), (x, y+.043*side, z), .026, 16)
            for i in range(10):
                a = i*pi/5
                dx, dz = .088*cos(a), .088*sin(a)
                u, v = .017*sin(a)*side*end, .017*cos(a)*side*end
                rod('253441', (x+dx-u, y-.026, z+dz+v), (x+dx+u, y+.026, z+dz-v), .012)
    # Front sensor, emergency stop, direction chevrons and raised lidar assembly.
    box(dark, .392, 0, .12, .012, .114, .045, .004)
    for y in (-.024, .024):
        rod('238AB0', (.398, y, .12), (.4, y, .12), .014, 24)
    for color, r, low, high in [('F4C422', .045, .184, .198), (red, .029, .198, .224)]:
        rod(color, (-.251, 0, low), (-.251, 0, high), r, 24)
    for x in (.18, .245):
        for s in (-1, 1):
            box(orange, x, s*.034, .19, .091, .017, .007, yaw=-s*.82)
    for color, r, low, high in [
            (dark, .094, .184, .2), (shell, .064, .2, .279), (orange, .075, .279, .298),
            (dark, .08, .298, .32), (cyan, .078, .32, .325),
            ('0B2337', .076, .325, .372), (shell, .08, .372, .386),
            (dark, .052, .386, .389)]:
        rod(color, (0, 0, low), (0, 0, high), r, 36)
    m.write(base, folder, 'amr')
