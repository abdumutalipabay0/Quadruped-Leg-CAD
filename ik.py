"""Inverse kinematics for the 3-DOF leg. Frame: origin on the abduction axis,
x forward, y left, z up. Angles in degrees: (abduction, hip, knee)."""
import math

D1, D2, D3 = 74.0, 105.0, 110.0

def forward(abd, hip, knee):
    a, h, k = math.radians(abd), math.radians(hip), math.radians(hip + knee)
    x = D2 * math.sin(h) + D3 * math.sin(k)
    drop = D1 + D2 * math.cos(h) + D3 * math.cos(k)
    return x, drop * math.sin(a), -drop * math.cos(a)

def inverse(x, y, z):
    abd = math.atan2(y, -z)
    drop = math.hypot(y, z) - D1
    c = (x * x + drop * drop - D2 * D2 - D3 * D3) / (2 * D2 * D3)
    if abs(c) > 1:
        raise ValueError("foot target out of reach")
    knee = -math.acos(c)
    hip = math.atan2(x, drop) - math.atan2(D3 * math.sin(knee), D2 + D3 * math.cos(knee))
    return math.degrees(abd), math.degrees(hip), math.degrees(knee)

def step(phase, stride=60.0, lift=30.0, height=240.0):
    """Simple walking foot path, phase in [0, 1): half stance, half swing."""
    if phase < 0.5:
        return stride * (0.5 - 2 * phase), 0.0, -height
    u = (phase - 0.5) * 2
    return stride * (u - 0.5), 0.0, -height + lift * math.sin(math.pi * u)

if __name__ == "__main__":
    for i in range(8):
        target = step(i / 8)
        q = inverse(*target)
        print([round(v, 1) for v in target], "->", [round(v, 1) for v in q])
        assert all(abs(a - b) < 1e-6 for a, b in zip(forward(*q), target))
