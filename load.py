"""Static servo loads of the leg over one step, from ik.py: how heavy may the robot be?

In a trot two legs carry the robot, in a crawl three do, but the diagonal pair takes
nearly all of it, so both count as half the weight per leg. No accelerations, no
friction, leg weight ignored: keep the servos at half of their strength or below.
"""
import math
from ik import D1, D2, D3, inverse, step

SERVO = 0.96        # N*m, MG996R at 6 V. Measured on MG995s: 0.81, 0.96 and 0.99
MASS = 1.45         # kg, see the weight list in the README
STRIDE = 60.0       # mm
G = 9.81

def loads(x, height, mass, side=0.0):
    """Torque of (abduction, hip, knee) in N*m for a foot x mm ahead of the hip, in stance."""
    force = mass * G / 2
    _, hip, _ = inverse(x, side, -height)
    knee_x = D2 * math.sin(math.radians(hip))
    return tuple(force * abs(arm) / 1000 for arm in (side, x, x - knee_x))

def worst(height, mass=MASS, stride=STRIDE, side=0.0):
    points = [step(i / 200, stride=stride, height=height)[0] for i in range(100)]
    return [max(t) for t in zip(*(loads(x, height, mass, side) for x in points))]

if __name__ == "__main__":
    print(f"{MASS} kg, {STRIDE:.0f} mm stride, share of {SERVO} N*m\n")
    print("| Height, abduction axis to foot | Knee bend | Hip | Knee | Robot at half of the servo's strength |")
    print("|---|---|---|---|---|")
    for height in (220, 230, 240, 250, 260, 270):
        _, hip, knee = worst(height)
        limit = MASS * SERVO / 2 / max(hip, knee)
        bend = -inverse(0, 0, -height)[2]
        print(f"| {height} mm | {bend:.0f}° | {100 * hip / SERVO:.0f}% | {100 * knee / SERVO:.0f}% | {limit:.1f} kg |")
    # The foot has to stay under the abduction axis: 10 mm outside cost
    print(f"\nEach 10 mm that the foot stands outside the abduction axis: {100 * loads(0, 240, MASS, 10)[0] / SERVO:.0f}% on that servo.")
