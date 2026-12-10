from math import acos, atan2, cos, pi, sin, sqrt
D1, L2, L3, D4, D5, D6 = 0.1625, 0.425, 0.3922, 0.1333, 0.0997, 0.0996
TOOL = 0.15  # assumed distance from flange to fingertips


def ik(x, y, z):
    """Joint angles putting the fingertips at (x, y, z) in base_link, pointing down."""
    x, y = -x, -y  # UR's maths frame is base_link turned 180 degrees
    r = -sqrt(x * x + y * y - D4 * D4)
    q1 = atan2(y, x) - atan2(-D4, r)
    u, v = r + D5, D1 - (z + TOOL + D6)
    c3 = (u * u + v * v - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    q3 = acos(c3)  # raises ValueError if the point cannot be reached
    q2 = atan2(v, -u) - atan2(L3 * sin(q3), L2 + L3 * c3)
    return [atan2(sin(q1), cos(q1)), q2, q3, -pi / 2 - q2 - q3, -pi / 2, 0.0]
