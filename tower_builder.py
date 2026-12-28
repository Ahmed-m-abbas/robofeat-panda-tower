"""A real robot arm (Franka Panda) builds a tower. Metres, seconds, radians."""
import random
from math import acos, atan2, cos, hypot, pi, sin

from controller import Supervisor

# ---------- 1. numbers to change ----------
LOOKS = 1           # how many times the robot looks at the last cube
SPEED = 1.0         # 1.0 is the limit of the real robot
CUBES = 12
LOOK_ERROR = 0.010  # one look is wrong by about 10 mm
SEED = 1            # another number gives other mistakes
KNOCK = True        # hit the finished tower
SIZE = 0.05         # one cube
MARK = (0.45, 0.15)

robot = Supervisor()
dt = int(robot.getBasicTimeStep())
world = robot.getRoot().getField("children")
dice = random.Random(SEED)


# ---------- 2. build the world ----------
def add_box(name, place, size, colour, turn=0, physics=""):
    world.importMFNodeFromString(-1, f"""DEF {name} Solid {{
      translation {place}  rotation 0 0 1 {turn}  name "{name}"  {physics}
      children [ Shape {{
        appearance PBRAppearance {{ baseColor {colour} roughness 0.6 metalness 0 }}
        geometry Box {{ size {size} }} }} ]
      boundingObject Box {{ size {size} }} }}""")
    return robot.getFromDef(name)


def build_world():
    """A floor, a mark, and two curved rows of cubes. Return the cubes."""
    world.importMFNodeFromString(-1, """DirectionalLight {
      direction -0.5 0.4 -1  intensity 2.5  ambientIntensity 0.7  castShadows TRUE }""")
    camera = world.getMFNode(1)
    camera.getField("position").setSFVec3f([1.95, 1.45, 0.95])
    camera.getField("orientation").setSFRotation([0.1182, 0.0418, -0.9921, 2.467])
    add_box("FLOOR", "0 0 -0.05", "4 4 0.1", "0.30 0.36 0.42")
    add_box("MARK", f"{MARK[0]} {MARK[1]} -0.049", "0.12 0.12 0.1", "0.9 0.9 0.9")
    cubes = []
    for k in range(CUBES):
        far, turn = (0.38, 0.50)[k // 6 % 2], -1.66 + 0.19 * (k % 6)
        colour = [0.5 + 0.45 * cos(6.28 * (k / 12 + shift)) for shift in (0, 0.67, 0.33)]
        cubes.append(add_box(f"CUBE{k + 1}", f"{far * cos(turn)} {far * sin(turn)} {SIZE / 2}",
                             f"{SIZE} {SIZE} {SIZE}", "{:.2f} {:.2f} {:.2f}".format(*colour),
                             turn, "physics Physics { density -1 mass 0.08 }"))
    return cubes


# ---------- 3. arm maths ----------
UPPER, LOWER = hypot(0.316, 0.0825), hypot(0.384, 0.0825)       # two long bones
BEND1, BEND2 = atan2(0.0825, 0.316), atan2(0.0825, 0.384)       # the elbow is not in line
SHOULDER, WRIST, HAND = 0.333, 0.088, 0.2104                    # up, forward, down


def angles_for(x, y, z):
    """Seven motor angles that put the fingers at x, y, z. The hand looks down."""
    out, up = hypot(x, y) - WRIST, z + HAND - SHOULDER
    line = hypot(out, up)
    shoulder = acos((UPPER ** 2 + line ** 2 - LOWER ** 2) / (2 * UPPER * line))
    elbow = acos((UPPER ** 2 + LOWER ** 2 - line ** 2) / (2 * UPPER * LOWER))
    lift = atan2(out, up) - shoulder - BEND1
    bend = elbow - pi - BEND1 - BEND2
    return [atan2(y, x), lift, 0, bend, 0, lift - bend, 3 * pi / 4]


# ---------- 4. move ----------
FASTEST = [2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61]        # radians a second
HARDEST = [15, 7.5, 10, 12.5, 15, 20, 20]                       # how fast the speed may change
motors = [robot.getDevice(f"panda_joint{k}") for k in range(1, 8)]
fingers = [robot.getDevice("panda_finger::" + side) for side in ("left", "right")]


def wait(seconds):
    for _ in range(round(seconds * 1000 / dt)):
        if robot.step(dt) == -1:
            raise SystemExit


def plan(path, seconds):
    """All motor angles for one move: start slowly, end slowly."""
    ticks = round(seconds * 1000 / dt)
    return [path(u * u * (3 - 2 * u)) for u in (k / ticks for k in range(ticks + 1))]


def too_fast(points):
    """Is any motor over the limit of the real robot?"""
    t = dt / 1000
    for k in range(7):
        a = [points[0][k]] + [p[k] for p in points] + [points[-1][k]]
        v = [(q - p) / t for p, q in zip(a, a[1:])]
        if max(map(abs, v)) > SPEED * FASTEST[k]:
            return True
        if max(abs(q - p) / t for p, q in zip(v, v[1:])) > SPEED ** 2 * HARDEST[k]:
            return True
    return False


def move(path):
    """Find the shortest time that is not too fast. Then go."""
    seconds = 0.2
    while too_fast(points := plan(path, seconds)):
        seconds *= 1.1
    for angles in points:
        for motor, angle in zip(motors, angles):
            motor.setPosition(angle)
        wait(dt / 1000)


def turn_to(old, new):
    """All motors move together."""
    move(lambda u: [p + (q - p) * u for p, q in zip(old, new)])


def up_down(x, y, z0, z1):
    """The hand moves on a straight line."""
    move(lambda u: angles_for(x, y, z0 + (z1 - z0) * u))


def hand(gap):
    for finger in fingers:
        finger.setPosition(gap / 2)
    wait(0.35)


# ---------- 5. look ----------
def look(x, y):
    """Look many times and take the average."""
    total_x = total_y = 0
    for _ in range(LOOKS):
        total_x += x + dice.gauss(0, LOOK_ERROR)
        total_y += y + dice.gauss(0, LOOK_ERROR)
    return total_x / LOOKS, total_y / LOOKS


def standing(cubes):
    """How many cubes are in the tower?"""
    heights = [cube.getPosition()[2] for cube in cubes]
    return sum(abs(z - SIZE * (k + 0.5)) < 0.01 for k, z in enumerate(heights))


# ---------- 6. build the tower ----------
def build_tower(cubes):
    home = angles_for(0.45, 0, 0.3)
    turn_to(home, home)
    hand(0.08)
    here = home
    for k, cube in enumerate(cubes):
        x, y, z = cube.getPosition()
        high = min(0.69, max(0.22, SIZE * (k + 1) + 0.09))      # above the tower
        turn_to(here, angles_for(x, y, high))
        up_down(x, y, high, z)
        hand(SIZE - 0.002)
        up_down(x, y, z, high)
        if standing(cubes[:k]) < k:         # it fell while we were away
            return k
        goal = look(*(cubes[k - 1].getPosition()[:2] if k else MARK))
        turn_to(angles_for(x, y, high), angles_for(*goal, high))
        up_down(*goal, high, SIZE * (k + 0.5) + 0.002)
        hand(0.08)
        up_down(*goal, SIZE * (k + 0.5) + 0.002, high)
        here = angles_for(*goal, high)
        wait(0.3)
        if standing(cubes[:k + 1]) <= k:
            return k
    return len(cubes)


def knock_down():
    """Go to the side of the tower, then swing."""
    side = angles_for(*MARK, 0.69)
    away, low = side[:], angles_for(0.45, 0, 0.35)
    away[0] = low[0] = side[0] - 0.7
    turn_to(side, away)
    turn_to(away, low)
    turn_to(low, [low[0] + 1.6] + low[1:])


tower = build_world()
wait(0.5)
count = build_tower(tower)
print(f"{count} cubes in {robot.getTime():.0f} seconds",
      "- finished!" if count == CUBES else "- the tower fell")
if KNOCK and count == CUBES:
    wait(1)
    knock_down()
