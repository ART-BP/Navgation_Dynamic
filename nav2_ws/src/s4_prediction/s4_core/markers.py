"""RViz time layers. The discs show center error, not physical occupancy."""

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .forecast import NS, OFFSETS

COLORS = ((.00, .90, .82), (.03, .64, 1.), (.43, .31, .99),
          (1., .61, .02), (.98, .18, .26))


def markers(frame, show_step=0):
    output = MarkerArray()
    output.markers.append(Marker(header=frame.header, action=Marker.DELETEALL))
    if not frame.predictions:
        return output
    for i, dt in enumerate(OFFSETS):
        if show_step and show_step != i+1:
            continue
        r, g, b = COLORS[i]

        def add(kind, key, alpha=1.):
            m = Marker(header=frame.header, ns=f'+{dt/NS:.2f} s', id=key, type=kind)
            m.pose.orientation.w = 1.
            m.color = ColorRGBA(r=r, g=g, b=b, a=alpha)
            m.lifetime = Duration(nanosec=400_000_000)
            output.markers.append(m)
            return m

        # Place the time key above both S3 maps in the default top-down view.
        label = add(Marker.TEXT_VIEW_FACING, -1)
        label.text = label.ns
        label.scale.z = .64
        label.pose.position = Point(x=0. if show_step else (i-2)*4.2, y=11.85, z=.4)
        line = add(Marker.LINE_LIST, 0)
        line.scale.x = .075
        dots = add(Marker.SPHERE_LIST, 1)
        dots.scale.x = dots.scale.y = dots.scale.z = .16
        for key, p in enumerate(frame.predictions, 2):
            step = p.steps[i]
            dot = Point(x=step.center.x, y=step.center.y, z=.40)
            # In single-step view keep the line connected to the measured position.
            for k in range(0 if show_step else i, i+1):
                prev = p.position if k == 0 else p.steps[k-1].center
                end = p.steps[k].center
                line.points.extend([Point(x=prev.x, y=prev.y, z=.40),
                                    Point(x=end.x, y=end.y, z=.40)])
            dots.points.append(dot)
            if step.error_radius > 0.:
                disc = add(Marker.CYLINDER, key, .28)
                disc.pose.position = Point(x=dot.x, y=dot.y, z=.17+i*.025)
                disc.scale.x = disc.scale.y = 2 * step.error_radius
                disc.scale.z = .008
    return output
