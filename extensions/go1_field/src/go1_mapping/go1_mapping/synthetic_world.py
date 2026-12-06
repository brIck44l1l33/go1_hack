"""Asymmetric room used only in offline/integration tests; never a real map."""
import math

SEGMENTS = [((-3., -2.), (5., -2.)), ((5., -2.), (5., 4.)),
            ((5., 4.), (-3., 4.)), ((-3., 4.), (-3., -2.)),
            ((2., 1.), (3., 1.)), ((3., 1.), (3., 2.)),
            ((3., 2.), (2., 2.)), ((2., 2.), (2., 1.)),
            ((-1.5, 1.5), (-0.5, 2.5))]


def pose_at(t):
    # Hold the first pose for startup, then follow a smooth closed ellipse.
    a = max(0., min(t - 5., 70.)) * math.tau / 70.
    return (0.65 * math.sin(a), 0.45 * (1. - math.cos(a)), 0.20 * math.sin(a))


def ranges_at(x, y, yaw, n=360):
    result = []
    for i in range(n):
        angle = yaw + i * math.tau / n
        dx, dy = math.cos(angle), math.sin(angle)
        best = math.inf
        for (ax, ay), (bx, by) in SEGMENTS:
            sx, sy = bx-ax, by-ay
            denominator = dx*sy - dy*sx
            if abs(denominator) < 1e-10:
                continue
            qx, qy = ax-x, ay-y
            t = (qx*sy-qy*sx)/denominator
            u = (qx*dy-qy*dx)/denominator
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        result.append(best if 0.03 <= best <= 12.0 else math.inf)
    return result
