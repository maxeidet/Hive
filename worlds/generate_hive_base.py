#!/usr/bin/env python3
"""Genererar worlds/hive_base.sdf: ett militärt tältläger i en svensk barrskog.

Träden är meshen från Fuel-modellerna "Pine Tree" och "Oak tree" (samma trädfamilj
som Baylands), lagrade i worlds/trees/. Allt annat är SDF-primitiver.
Kräver Gazebo Harmonic (sdformat 14).

Kör från repots rot:  python3 worlds/generate_hive_base.py
Slumpen är seedad, så samma skript ger alltid samma värld.

Med --forest skrivs i stället worlds/hive_forest.sdf: samma läger, väg och fordon, men
glesare detaljerad skog runt lägret (med ett litet tätt bestånd), en smal skogsväg norrut,
en liten sjö och lågdetaljerad skog över hela marken ut till 500 m. Den yttre skogen bakas
till några få OBJ-meshar i worlds/hive_forest/ (se OUTER_*), så den laddar snabbt och
kostar lite minne och fysik.
"""

import math
import random
import sys
from pathlib import Path

FOREST = "--forest" in sys.argv[1:]
WORLD_NAME = "hive_forest" if FOREST else "hive_base"
OUT = Path(__file__).with_name(f"{WORLD_NAME}.sdf")
rng = random.Random(206)

# ----------------------------------------------------------------------------
# Färger (RGBA)
# ----------------------------------------------------------------------------
MOSS = (0.23, 0.30, 0.15, 1)
SPRUCE = (0.10, 0.20, 0.10, 1)
SPRUCE_DARK = (0.07, 0.15, 0.08, 1)
PINE_BARK = (0.55, 0.33, 0.20, 1)
PINE_CROWN = (0.16, 0.27, 0.13, 1)
SPRUCE_BARK = (0.30, 0.22, 0.16, 1)
BIRCH_BARK = (0.88, 0.87, 0.82, 1)
BIRCH_LEAF = (0.35, 0.52, 0.18, 1)
GRANITE = (0.45, 0.44, 0.43, 1)
GRANITE_LICHEN = (0.55, 0.56, 0.50, 1)
BLUEBERRY = (0.18, 0.32, 0.14, 1)
DIRT = (0.40, 0.32, 0.22, 1)
GRAVEL = (0.50, 0.45, 0.38, 1)
RUT = (0.30, 0.24, 0.17, 1)
TENT = (0.27, 0.31, 0.20, 1)
TENT_DARK = (0.20, 0.23, 0.15, 1)
FM_GREEN = (0.24, 0.30, 0.20, 1)   # svensk försvarsmaktsgrön
FM_DARK = (0.12, 0.15, 0.10, 1)
FM_BROWN = (0.33, 0.27, 0.18, 1)
FM_BLACK = (0.08, 0.08, 0.07, 1)
RUBBER = (0.05, 0.05, 0.05, 1)
STEEL = (0.25, 0.25, 0.25, 1)
GLASS = (0.10, 0.14, 0.17, 1)
CANVAS = (0.30, 0.33, 0.22, 1)
WOOD = (0.50, 0.36, 0.22, 1)
ASH = (0.20, 0.19, 0.18, 1)
WHITE = (0.9, 0.9, 0.9, 1)


def f(x):
    return f"{x:.3f}".rstrip("0").rstrip(".") if isinstance(x, float) else str(x)


def pose(*p):
    return " ".join(f(float(v)) for v in p)


def material(c):
    rgba = " ".join(f(float(v)) for v in c)
    return f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>0.05 0.05 0.05 1</specular></material>"


def geom(kind, *dims):
    if kind == "box":
        return f"<box><size>{pose(*dims)}</size></box>"
    if kind == "cyl":
        return f"<cylinder><radius>{f(float(dims[0]))}</radius><length>{f(float(dims[1]))}</length></cylinder>"
    if kind == "cone":
        return f"<cone><radius>{f(float(dims[0]))}</radius><length>{f(float(dims[1]))}</length></cone>"
    if kind == "sphere":
        return f"<sphere><radius>{f(float(dims[0]))}</radius></sphere>"
    if kind == "ell":
        return f"<ellipsoid><radii>{pose(*dims)}</radii></ellipsoid>"
    if kind == "cap":
        return f"<capsule><radius>{f(float(dims[0]))}</radius><length>{f(float(dims[1]))}</length></capsule>"
    raise ValueError(kind)


class Model:
    """Statisk modell med en länk; delar läggs till som visual (+ ev. collision)."""

    def __init__(self, name, p=(0, 0, 0, 0, 0, 0)):
        self.name, self.pose, self.parts, self.n = name, p, [], 0

    def add(self, kind, dims, p, color, collide=False, shadows=True):
        self.n += 1
        g = geom(kind, *dims)
        # DART saknar kon-kollision; en smalare cylinder räcker gott
        cg = geom("cyl", dims[0] * 0.6, dims[1]) if kind == "cone" else g
        cs = "" if shadows else "<cast_shadows>false</cast_shadows>"
        self.parts.append(
            f'<visual name="v{self.n}"><pose>{pose(*p)}</pose><geometry>{g}</geometry>{material(color)}{cs}</visual>'
        )
        if collide:
            self.parts.append(
                f'<collision name="c{self.n}"><pose>{pose(*p)}</pose><geometry>{cg}</geometry></collision>'
            )

    def sdf(self):
        body = "\n        ".join(self.parts)
        return (
            f'    <model name="{self.name}">\n'
            f"      <static>true</static>\n"
            f"      <pose>{pose(*self.pose)}</pose>\n"
            f'      <link name="link">\n        {body}\n      </link>\n'
            f"    </model>\n"
        )


models = []

# ----------------------------------------------------------------------------
# Layout
# ----------------------------------------------------------------------------
# Lägret ligger inne i tät skog kring origo, där drönaren spawnar.
# Träd växer ända fram till och mellan tälten; bara objekten själva har fri yta.
# Grusvägen går öst-väst söder om lägret med en svag kurva, och en infart
# leder norrut in till fordonsplatsen.
WORLD_R = 120.0
TREE_TARGET = 900
MIN_TREE_D = 4.8
SPAWN_FREE_R = 12.0

TENTS = [(-14, 10, 0.3), (-4, 17, -0.2), (7, 16, 0.5), (-18, -2, 1.2), (17, 6, 2.4)]
# Fria cirklar (x, y, radie) kring lägrets objekt
# Origo hålls fri för drönarens start
CAMP_ZONES = [(0, 0, 7.0)] + [(tx, ty, 4.2) for tx, ty, _ in TENTS] + [
    (-3, 6, 3.0),     # eldstad
    (-9, -5.5, 4.5),  # stabsbord under kamouflagenät
    (-10, 18.5, 1.5), # vedtrave
    (-24, -12, 3.0),  # flyttblock
]
VEH_AREA = (5.0, 23.0, -21.0, -8.0)  # xmin, xmax, ymin, ymax


def road_y(x):
    return -38.0 + 7.0 * math.sin(x / 45.0)


ROAD_X = (-500.0, 500.0) if FOREST else (-150.0, 150.0)
ROAD_W = 5.0
ACCESS_X = 12.0  # infartens x-läge


def dist_to_road(x, y):
    return abs(y - road_y(x))


def in_access(x, y, margin=0.0):
    return abs(x - ACCESS_X) < 3.5 + margin and road_y(ACCESS_X) - 2 < y < -8


# --- bara --forest -----------------------------------------------------------
OUTER_HALF = 495.0  # den yttre skogen fyller markplanet (1000 x 1000 m) ut till hit
TRACK_W = 3.0
TRACK_X0 = -62.0  # där skogsvägen lämnar grusvägen
TRACK_Y0 = road_y(TRACK_X0)
LAKE = (-82.0, 52.0, 18.0, 12.0)  # mitt x, y och halvaxlar: ~100 m väster om lägret
WATER = (0.10, 0.19, 0.24, 1)
SHORE = (0.24, 0.21, 0.15, 1)


def track_x(y):
    return TRACK_X0 + 14.0 * math.sin((y - TRACK_Y0) / 35.0)


def dist_to_track(x, y):
    if y < TRACK_Y0 - TRACK_W:
        return math.inf
    return abs(x - track_x(y)) * 0.93  # kurvan lutar högst ~22 grader


def lake_clearance(x, y):
    """Ungefärligt avstånd till sjöns strand (negativt = i vattnet)."""
    lx, ly, rx, ry = LAKE
    return (math.hypot((x - lx) / rx, (y - ly) / ry) - 1.0) * min(rx, ry)


# ----------------------------------------------------------------------------
# Mark
# ----------------------------------------------------------------------------
ground = Model("ground_plane")
ground.parts.append(
    "<collision name=\"collision\"><geometry><plane><normal>0 0 1</normal><size>1000 1000</size></plane></geometry>"
    "<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"
)
ground.parts.append(
    f"<visual name=\"visual\"><geometry><plane><normal>0 0 1</normal><size>1000 1000</size></plane></geometry>{material(MOSS)}</visual>"
)
models.append(ground)

# ----------------------------------------------------------------------------
# Grusväg (segment längs en kurva) + infart
# ----------------------------------------------------------------------------
road = Model("dirt_road")
step = 6.0
x = ROAD_X[0]
while x < ROAD_X[1]:
    x2 = x + step
    y1, y2 = road_y(x), road_y(x2)
    L = math.hypot(x2 - x, y2 - y1) + 0.4
    yaw = math.atan2(y2 - y1, x2 - x)
    cx, cy = (x + x2) / 2, (y1 + y2) / 2
    road.add("box", (L, ROAD_W, 0.04), (cx, cy, 0.02, 0, 0, yaw), DIRT, shadows=False)
    # Hjulspår och grusad mittsträng
    for off, col in ((-1.1, RUT), (1.1, RUT), (0.0, GRAVEL)):
        ox, oy = -math.sin(yaw) * off, math.cos(yaw) * off
        w = 0.5 if col is RUT else 0.6
        road.add("box", (L, w, 0.02), (cx + ox, cy + oy, 0.045, 0, 0, yaw), col, shadows=False)
    x = x2
# Infart från vägen upp till gläntan
ay0 = road_y(ACCESS_X)
alen = -6 - ay0
road.add("box", (4.0, alen, 0.04), (ACCESS_X, ay0 + alen / 2, 0.021, 0, 0, 0), DIRT, shadows=False)
for off in (-0.9, 0.9):
    road.add("box", (0.45, alen, 0.02), (ACCESS_X + off, ay0 + alen / 2, 0.046, 0, 0, 0), RUT, shadows=False)
# Uppställningsplats för fordon i gläntan (grus)
road.add("box", (16, 10, 0.04), (14, -14, 0.022, 0, 0, 0), GRAVEL, shadows=False)
models.append(road)

if FOREST:
    # Smal skogsväg (traktorväg) norrut från grusvägen, väster om lägret, förbi sjön
    track = Model("forest_track")
    y = TRACK_Y0
    while y < OUTER_HALF:
        y2 = min(y + 6.0, OUTER_HALF)
        x1, x2 = track_x(y), track_x(y2)
        L = math.hypot(x2 - x1, y2 - y) + 0.4
        yaw = math.atan2(y2 - y, x2 - x1)
        cx, cy = (x1 + x2) / 2, (y + y2) / 2
        track.add("box", (L, TRACK_W, 0.03), (cx, cy, 0.015, 0, 0, yaw), DIRT, shadows=False)
        for off in (-0.8, 0.8):
            ox, oy = -math.sin(yaw) * off, math.cos(yaw) * off
            track.add("box", (L, 0.45, 0.02), (cx + ox, cy + oy, 0.035, 0, 0, yaw), RUT, shadows=False)
        # Gräsremsa i mitten
        track.add("box", (L, 0.5, 0.02), (cx, cy, 0.035, 0, 0, yaw), MOSS, shadows=False)
        y = y2
    models.append(track)

    # Liten skogssjö: platt ellipsoid med en strandkant av dy under
    lake = Model("lake")
    lx, ly, lrx, lry = LAKE
    lake.add("ell", (lrx + 2.0, lry + 2.0, 0.05), (lx, ly, 0.0, 0, 0, 0), SHORE, shadows=False)
    lake.add("ell", (lrx, lry, 0.08), (lx, ly, 0.0, 0, 0, 0), WATER, shadows=False)
    models.append(lake)

# ----------------------------------------------------------------------------
# Skog: tall- och lövträdsmeshen från Fuel-modellerna "Pine Tree" och "Oak tree"
# (samma trädfamilj som Baylands, CC0), lagrade i worlds/trees/. De refereras
# via /workspace där startskripten monterar repot, så inget hämtas över nätet.
# Varje 40x40 m-ruta blir en statisk modell för att hålla nere antalet entiteter.
# ----------------------------------------------------------------------------
TREES = "/workspace/worlds/trees"
# name: (mesh, grenlövstextur, barktextur, kronradie/skala, höjd/skala, stamradie/skala)
TREE_TYPES = {
    "pine": ("pine_tree.dae", "pine_branch.png", "pine_bark.png", 1.6, 5.0, 0.15),
    "oak": ("oak_tree.dae", "oak_branch.png", "oak_bark.png", 5.0, 6.5, 0.2),
}

# Kollisionscylindrar nerifrån och upp: (från, till, radie), allt per skala. Mätt på meshen.
# Högst två per träd: med tre gick simuleringen i 0,63x realtid och med fyra i 0,4x.
TREE_SOLIDS = {
    "pine": [(0, 3.0, 0.45), (3.0, 4.5, 0.2)],
    "oak": [(0, 2.6, 0.3), (2.6, 4.9, 1.75)],
}

# Gles skog söder om vägen: cirklar (x, y, radie) där bara en del av träden får stå kvar.
SPARSE_WOODS = [(-45, -75, 22), (12, -82, 24), (62, -68, 20)]
SPARSE_KEEP = 0.2
sparse_rng = random.Random(7)  # egen slump, så resten av världen blir som förut


def thinned_out(x, y):
    in_sparse = any(math.hypot(x - sx, y - sy) < r for sx, sy, r in SPARSE_WOODS)
    return in_sparse and sparse_rng.random() > SPARSE_KEEP


def add_tree(m, kind, x, y, s, yaw):
    mesh, leaf, bark, crown_r, height, trunk_r = TREE_TYPES[kind]
    m.n += 1
    p = pose(x, y, 0, 0, 0, yaw)
    for sub, tex, extra in (("Branch", leaf, "<double_sided>true</double_sided>"), ("Bark", bark, "")):
        m.parts.append(
            f'<visual name="v{m.n}_{sub}"><pose>{p}</pose><geometry><mesh><uri>{TREES}/{mesh}</uri>'
            f"<submesh><name>{sub}</name></submesh><scale>{pose(s, s, s)}</scale></mesh></geometry>"
            f"<material>{extra}<diffuse>1 1 1</diffuse><pbr><metal><albedo_map>{TREES}/{tex}</albedo_map>"
            f"</metal></pbr></material><cast_shadows>false</cast_shadows></visual>"
        )
    # Förenklad kollision: staplade cylindrar som ligger inuti kronan på varje höjd. En enda
    # cylinder är solid där det inte finns några löv, och det kan ingen lidar eller kamera se.
    for k, (z0, z1, r) in enumerate(TREE_SOLIDS[kind], 1):
        m.parts.append(
            f'<collision name="c{m.n}_{k}"><pose>{pose(x, y, (z0 + z1) / 2 * s, 0, 0, 0)}</pose>'
            f"<geometry>{geom('cyl', r * s, (z1 - z0) * s)}</geometry></collision>"
        )


def zone_clearance(x, y):
    """Avstånd från (x, y) till närmaste lägerobjekt (negativt = inuti)."""
    d = min(math.hypot(x - zx, y - zy) - zr for zx, zy, zr in CAMP_ZONES)
    # Fordonsplatsen är en rektangel
    dx = max(VEH_AREA[0] - x, 0, x - VEH_AREA[1])
    dy = max(VEH_AREA[2] - y, 0, y - VEH_AREA[3])
    return min(d, math.hypot(dx, dy))


def clear_of_road(x, y, margin):
    ok = dist_to_road(x, y) > ROAD_W / 2 + margin and not in_access(x, y, margin)
    if FOREST:  # skogsvägen och sjön hålls också fria
        ok = ok and dist_to_track(x, y) > TRACK_W / 2 + margin and lake_clearance(x, y) > margin
    return ok


CELL = 40.0
forests = {}
grid = {}
placed = 0
removed = 0
tries = 0
# --forest: glesare (bara en del av de mättat utplacerade träden står kvar), utom i ett
# litet tätt bestånd där träden står närmare och alla får stå kvar.
DENSE_STANDS = [(52.0, 58.0, 20.0), (-60.0, -95.0, 14.0)]
FOREST_KEEP = 0.33
forest_rng = random.Random(311)


def in_dense(x, y):
    return any(math.hypot(x - sx, y - sy) < r for sx, sy, r in DENSE_STANDS)


while FOREST and tries < 160000:
    tries += 1
    x, y = forest_rng.uniform(-WORLD_R, WORLD_R), forest_rng.uniform(-WORLD_R, WORLD_R)
    if math.hypot(x, y) > WORLD_R:
        continue
    near_road = dist_to_road(x, y) < 12 or dist_to_track(x, y) < 8 or lake_clearance(x, y) < 8
    kind = "oak" if forest_rng.random() < (0.3 if near_road else 0.08) else "pine"
    s = forest_rng.uniform(1.3, 1.7) if kind == "oak" else forest_rng.uniform(2.6, 4.0)
    crown = TREE_TYPES[kind][3] * s
    if not clear_of_road(x, y, 1.5 + crown * 0.3) or zone_clearance(x, y) < crown * 0.75:
        continue
    if math.hypot(x, y) - crown < SPAWN_FREE_R:
        continue
    dense = in_dense(x, y)
    spacing = 3.4 if dense else 4.4
    gx, gy = int(x // 5), int(y // 5)
    if any((px - x) ** 2 + (py - y) ** 2 < spacing ** 2
           for ix in range(gx - 1, gx + 2) for iy in range(gy - 1, gy + 2)
           for px, py in grid.get((ix, iy), ())):
        continue
    grid.setdefault((gx, gy), []).append((x, y))
    sparse = any(math.hypot(x - sx, y - sy) < r for sx, sy, r in SPARSE_WOODS)
    keep = 1.0 if dense else 0.12 if sparse else FOREST_KEEP
    if forest_rng.random() > keep:
        continue
    placed += 1
    key = (int(x // CELL), int(y // CELL))
    if key not in forests:
        forests[key] = Model(f"forest_{len(forests)}")
    add_tree(forests[key], kind, x, y, s, forest_rng.uniform(0, 2 * math.pi))
while not FOREST and placed < TREE_TARGET and tries < 200000:
    tries += 1
    x, y = rng.uniform(-WORLD_R, WORLD_R), rng.uniform(-WORLD_R, WORLD_R)
    if math.hypot(x, y) > WORLD_R:
        continue
    # Lövträd mest längs vägen, annars tall/gran
    near_road = dist_to_road(x, y) < 12
    kind = "oak" if rng.random() < (0.3 if near_road else 0.08) else "pine"
    s = rng.uniform(1.3, 1.7) if kind == "oak" else rng.uniform(2.6, 4.0)
    crown = TREE_TYPES[kind][3] * s
    # Kronan får hänga ut över vägkanten men inte ner på lägret
    if not clear_of_road(x, y, 1.5 + crown * 0.3):
        continue
    clear = zone_clearance(x, y)
    if clear < crown * 0.75:
        continue
    # Hela kronan hålls utanför startytan så följkameran inte hamnar i ett träd
    if math.hypot(x, y) - crown < SPAWN_FREE_R:
        continue
    gx, gy = int(x // 5), int(y // 5)
    ok = True
    for ix in range(gx - 2, gx + 3):
        for iy in range(gy - 2, gy + 3):
            for px, py in grid.get((ix, iy), ()):
                if (px - x) ** 2 + (py - y) ** 2 < MIN_TREE_D ** 2:
                    ok = False
    if not ok:
        continue
    grid.setdefault((gx, gy), []).append((x, y))
    placed += 1
    key = (int(x // CELL), int(y // CELL))
    if key not in forests:
        forests[key] = Model(f"forest_{len(forests)}")
    yaw = rng.uniform(0, 2 * math.pi)
    if thinned_out(x, y):
        removed += 1
        continue
    add_tree(forests[key], kind, x, y, s, yaw)
models.extend(m for m in forests.values() if m.parts)

# ----------------------------------------------------------------------------
# --forest: lågdetaljerad skog utanför den detaljerade (r > WORLD_R) ut till markplanets kant.
# Varje träd är några få trianglar (kon/dubbelkon + tresidig stam). Alla träd i en
# 100 x 100 m-ruta bakas till en OBJ som är både visual och kollision: ~100 modeller i
# stället för tusentals, utan skuggor. Glest i grunden, med några täta bestånd och gläntor.
# ----------------------------------------------------------------------------
OUTER_DIR = OUT.with_name(WORLD_NAME)
OUTER_URI = f"/workspace/worlds/{WORLD_NAME}"
OUTER_CELL = 100.0
OUTER_STEP = 5.0  # ett kandidatträd per 5 x 5 m, slumpat inom rutan
OUTER_KEEP = 0.17  # andel kandidater som blir träd i den glesa skogen (~1 träd per 150 m2)
OUTER_DENSE = [(200, 150, 35), (-260, -180, 40), (330, -300, 30), (-150, 320, 30),
               (60, -260, 25), (-400, 250, 35), (420, 120, 30)]
OUTER_CLEARINGS = [(280, 260, 45), (-350, 60, 40), (150, -390, 40), (-300, -380, 35)]
OUTER_MTL = {  # namn: Kd
    "spruce": (0.07, 0.16, 0.08), "pine": (0.15, 0.26, 0.12), "birch": (0.33, 0.48, 0.17),
    "bark": (0.32, 0.23, 0.16), "birch_bark": (0.85, 0.84, 0.80),
}


class LowPoly:
    """Trianglar per material, skrivna som en OBJ med normaler per hörn."""

    def __init__(self):
        self.v, self.vn, self.faces = [], [], {}

    def vertex(self, p, n):
        k = 1 / math.sqrt(sum(c * c for c in n))
        self.v.append(p)
        self.vn.append(tuple(c * k for c in n))
        return len(self.v)

    def cone(self, mat, x, y, z0, r, length, sides):
        """Kon från z0 upp (eller, med negativ längd, ner) `length`."""
        apex = self.vertex((x, y, z0 + length), (0, 0, 1 if length > 0 else -1))
        a0 = rng.uniform(0, math.pi)
        ring = [self.vertex((x + r * math.cos(a0 + 2 * math.pi * k / sides),
                             y + r * math.sin(a0 + 2 * math.pi * k / sides), z0),
                            (math.cos(a0 + 2 * math.pi * k / sides),
                             math.sin(a0 + 2 * math.pi * k / sides), r / length))
                for k in range(sides)]
        f = self.faces.setdefault(mat, [])
        for k in range(sides):
            a, b = ring[k], ring[(k + 1) % sides]
            f.append((a, b, apex) if length > 0 else (b, a, apex))

    def trunk(self, mat, x, y, r, h):
        bottom, top = [], []
        for k in range(3):
            a = 2 * math.pi * k / 3
            c, s_ = math.cos(a), math.sin(a)
            bottom.append(self.vertex((x + r * c, y + r * s_, 0), (c, s_, 0)))
            top.append(self.vertex((x + r * c, y + r * s_, h), (c, s_, 0)))
        f = self.faces.setdefault(mat, [])
        for k in range(3):
            k1 = (k + 1) % 3
            f += [(bottom[k], bottom[k1], top[k1]), (bottom[k], top[k1], top[k])]

    def tree(self, x, y):
        roll = rng.random()
        if roll < 0.55:  # gran: två staplade koner nästan ner till marken
            h = rng.uniform(13, 21)
            self.trunk("bark", x, y, 0.25, h * 0.2)
            self.cone("spruce", x, y, h * 0.12, h * 0.19, h * 0.55, 6)
            self.cone("spruce", x, y, h * 0.42, h * 0.13, h * 0.58, 6)
        elif roll < 0.9:  # tall: lång stam, krona som dubbelkon högt upp
            h = rng.uniform(14, 20)
            self.trunk("bark", x, y, 0.22, h * 0.75)
            self.cone("pine", x, y, h * 0.72, h * 0.16, h * 0.28, 6)
            self.cone("pine", x, y, h * 0.72, h * 0.16, -h * 0.14, 6)
        else:  # björk: vit stam, rundare krona
            h = rng.uniform(9, 14)
            self.trunk("birch_bark", x, y, 0.15, h * 0.5)
            self.cone("birch", x, y, h * 0.6, h * 0.22, h * 0.4, 6)
            self.cone("birch", x, y, h * 0.6, h * 0.22, -h * 0.3, 6)

    def write(self, path):
        lines = [f"mtllib {WORLD_NAME}_trees.mtl"]
        lines += [f"v {x:.1f} {y:.1f} {z:.1f}" for x, y, z in self.v]
        lines += [f"vn {x:.2f} {y:.2f} {z:.2f}" for x, y, z in self.vn]
        for mat, faces in self.faces.items():
            lines.append(f"usemtl {mat}")
            lines += [f"f {a}//{a} {b}//{b} {c}//{c}" for a, b, c in faces]
        path.write_text("\n".join(lines) + "\n")


def outer_keep(x, y):
    if any(math.hypot(x - cx, y - cy) < r for cx, cy, r in OUTER_CLEARINGS):
        return 0.0
    if any(math.hypot(x - cx, y - cy) < r for cx, cy, r in OUTER_DENSE):
        return 0.95
    # Långsamt varierande täthet, så den glesa skogen inte blir jämn
    wave = math.sin(x / 61.0 + 1.3) * math.sin(y / 47.0 + 0.4) + 0.5 * math.sin((x + y) / 33.0)
    return max(0.04, OUTER_KEEP * (1.0 + 0.55 * wave))


outer_trees = 0
if FOREST:
    OUTER_DIR.mkdir(exist_ok=True)
    for old_obj in OUTER_DIR.glob("outer_*.obj"):  # rutornas numrering följer layouten
        old_obj.unlink()
    (OUTER_DIR / f"{WORLD_NAME}_trees.mtl").write_text("".join(
        f"newmtl {name}\nKa {r} {g} {b}\nKd {r} {g} {b}\nKs 0.02 0.02 0.02\nNs 4\n\n"
        for name, (r, g, b) in OUTER_MTL.items()))
    cells = {}
    n_steps = int(2 * OUTER_HALF // OUTER_STEP)
    for i in range(n_steps):
        for j in range(n_steps):
            x = -OUTER_HALF + (i + rng.uniform(0.15, 0.85)) * OUTER_STEP
            y = -OUTER_HALF + (j + rng.uniform(0.15, 0.85)) * OUTER_STEP
            if math.hypot(x, y) < WORLD_R + 2 or rng.random() > outer_keep(x, y):
                continue
            if not clear_of_road(x, y, 2.5):
                continue
            key = (int(x // OUTER_CELL), int(y // OUTER_CELL))
            cells.setdefault(key, LowPoly()).tree(x, y)
            outer_trees += 1
    for k, key in enumerate(sorted(cells)):
        name = f"outer_{k}.obj"
        cells[key].write(OUTER_DIR / name)
        uri = f"{OUTER_URI}/{name}"
        m = Model(f"outer_forest_{k}")
        m.parts.append(f'<visual name="visual"><geometry><mesh><uri>{uri}</uri></mesh></geometry>'
                       f"<cast_shadows>false</cast_shadows></visual>")
        m.parts.append(f'<collision name="collision"><geometry><mesh><uri>{uri}</uri></mesh>'
                       f"</geometry></collision>")
        m.n = 1
        models.append(m)

# ----------------------------------------------------------------------------
# Markvegetation: blåbärsris, granitblock, fallna stockar
# ----------------------------------------------------------------------------
under = Model("undergrowth")
for i in range(600):
    r = WORLD_R * math.sqrt(rng.random())
    a = rng.uniform(0, 2 * math.pi)
    x, y = r * math.cos(a), r * math.sin(a)
    if not clear_of_road(x, y, 0.8) or zone_clearance(x, y) < 1.0:
        continue
    under.add(
        "ell",
        (rng.uniform(0.6, 1.4), rng.uniform(0.6, 1.4), rng.uniform(0.2, 0.35)),
        (x, y, 0.05, 0, 0, rng.uniform(0, 3.14)),
        BLUEBERRY,
        shadows=False,
    )
models.append(under)

rocks = Model("granite_boulders")
for i in range(60):
    r = WORLD_R * math.sqrt(rng.random())
    a = rng.uniform(0, 2 * math.pi)
    x, y = r * math.cos(a), r * math.sin(a)
    if not clear_of_road(x, y, 1.5) or zone_clearance(x, y) < 3.0:
        continue
    sz = rng.uniform(0.6, 2.2)
    col = GRANITE if rng.random() < 0.6 else GRANITE_LICHEN
    rocks.add(
        "ell",
        (sz * rng.uniform(1.0, 1.6), sz * rng.uniform(0.8, 1.3), sz * rng.uniform(0.5, 0.8)),
        (x, y, sz * 0.2, rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), rng.uniform(0, 3.14)),
        col,
        collide=True,
    )
# Ett stort flyttblock i gläntans kant
rocks.add("ell", (3.2, 2.4, 1.8), (-24, -12, 0.6, 0, 0.05, 0.4), GRANITE, collide=True)
models.append(rocks)

logs = Model("fallen_logs")
for i in range(30):
    r = WORLD_R * math.sqrt(rng.random())
    a = rng.uniform(0, 2 * math.pi)
    x, y = r * math.cos(a), r * math.sin(a)
    if not clear_of_road(x, y, 2) or zone_clearance(x, y) < 6.0:
        continue
    L = rng.uniform(4, 9)
    logs.add("cyl", (rng.uniform(0.15, 0.3), L), (x, y, 0.22, 0, math.pi / 2, rng.uniform(0, 3.14)), SPRUCE_BARK, collide=True)
models.append(logs)

# ----------------------------------------------------------------------------
# Tält 20 (fem stycken): tolvkantigt pyramidtält med mittstång, låga väggar,
# ingång och kaminrör.
# ----------------------------------------------------------------------------
for i, (tx, ty, yaw) in enumerate(TENTS, 1):
    t = Model(f"tent_{i}", (tx, ty, 0, 0, 0, yaw))
    R = 3.0
    wall_h = 0.6
    roof_h = 2.6
    t.add("cyl", (R, wall_h), (0, 0, wall_h / 2, 0, 0, 0), TENT_DARK, collide=True)
    t.add("cone", (R + 0.15, roof_h), (0, 0, wall_h + roof_h / 2, 0, 0, 0), TENT, collide=True)
    # Topp och kaminrör
    t.add("cyl", (0.05, 0.4), (0, 0, wall_h + roof_h + 0.1, 0, 0, 0), WOOD)
    t.add("cyl", (0.07, 1.4), (1.0, 0.6, wall_h + roof_h - 0.2, 0, 0, 0), STEEL)
    t.add("cyl", (0.1, 0.12), (1.0, 0.6, wall_h + roof_h + 0.5, 0, 0, 0), STEEL)
    # Ingång (uppslagen tältduk) mot lägrets mitt (+x i tältets ram)
    t.add("box", (0.12, 1.1, 1.4), (R - 0.05, 0, 0.7, 0, -0.35, 0), FM_BLACK)
    t.add("box", (0.05, 0.6, 1.5), (R + 0.15, 0.65, 0.75, 0, -0.25, 0.4), TENT_DARK)
    # Tältlinor med pinnar
    for k in range(6):
        a = k * math.pi / 3 + math.pi / 6
        gx, gy = math.cos(a) * (R + 1.4), math.sin(a) * (R + 1.4)
        ex, ey = math.cos(a) * R, math.sin(a) * R
        L = math.hypot(math.hypot(gx - ex, gy - ey), wall_h)
        pitch = math.atan2(math.hypot(gx - ex, gy - ey), wall_h)
        t.add("cyl", (0.01, L), ((gx + ex) / 2, (gy + ey) / 2, wall_h / 2, 0, pitch, a + math.pi), (0.6, 0.6, 0.5, 1), shadows=False)
        t.add("cyl", (0.03, 0.25), (gx, gy, 0.1, 0, 0, 0), WOOD, shadows=False)
    models.append(t)

# ----------------------------------------------------------------------------
# Lägerutrustning
# ----------------------------------------------------------------------------
camp = Model("camp_gear")
# Eldstad med stenring och sittstockar
for k in range(10):
    a = k * 2 * math.pi / 10
    camp.add("ell", (0.25, 0.2, 0.15), (-3 + 0.9 * math.cos(a), 6 + 0.9 * math.sin(a), 0.08, 0, 0, a), GRANITE)
camp.add("cyl", (0.75, 0.03), (-3, 6, 0.015, 0, 0, 0), ASH, shadows=False)
for k in range(3):
    a = k * 2.1
    camp.add("cyl", (0.08, 0.9), (-3, 6, 0.2, 0.6 * math.cos(a), 0.6 * math.sin(a), 0), WOOD)
for (lx, ly, lyaw) in ((-3, 8.3, 0), (-5.3, 6, 1.57), (-0.7, 6.3, 1.4)):
    camp.add("cyl", (0.2, 2.4), (lx, ly, 0.2, 0, math.pi / 2, lyaw), SPRUCE_BARK, collide=True)
# Vedtrave
for row in range(3):
    for k in range(6 - row):
        camp.add("cyl", (0.1, 0.6), (-10 + k * 0.2 + row * 0.1, 18.5, 0.1 + row * 0.18, math.pi / 2, 0, 0), WOOD)
# Vapenställ / lådor och drivmedelsdunkar vid fordonsplatsen
for k in range(4):
    camp.add("box", (1.2, 0.6, 0.5), (8 + k * 1.3, -19, 0.25, 0, 0, 0), FM_GREEN, collide=True)
camp.add("box", (1.2, 0.6, 0.5), (8.6, -19, 0.75, 0, 0, 0.1), FM_GREEN, collide=True)
for k in range(6):
    camp.add("box", (0.17, 0.35, 0.47), (20 + k * 0.22, -18.5, 0.235, 0, 0, 0), FM_DARK, collide=True)
# Kamouflagenät på stolpar över ett stabsbord
for (px, py) in ((-12, -8), (-6, -8), (-12, -3), (-6, -3)):
    camp.add("cyl", (0.04, 2.5), (px, py, 1.25, 0, 0, 0), WOOD)
for k in range(12):
    col = (FM_GREEN, FM_BROWN, FM_DARK)[k % 3]
    camp.add(
        "box",
        (rng.uniform(1.5, 2.5), rng.uniform(1.5, 2.5), 0.02),
        (-9 + rng.uniform(-2.5, 2.5), -5.5 + rng.uniform(-2, 2), 2.5 + rng.uniform(-0.05, 0.05), 0, 0, rng.uniform(0, 3.14)),
        col,
    )
camp.add("box", (2.0, 0.9, 0.05), (-9, -5.5, 0.75, 0, 0, 0), WOOD, collide=True)
for (lx, ly) in ((-9.9, -5.9), (-8.1, -5.9), (-9.9, -5.1), (-8.1, -5.1)):
    camp.add("cyl", (0.03, 0.75), (lx, ly, 0.375, 0, 0, 0), STEEL)
camp.add("box", (0.5, 0.35, 0.3), (-9.4, -5.5, 0.93, 0, 0, 0.2), FM_DARK)  # radio
camp.add("cyl", (0.01, 2.5), (-9.25, -5.4, 2.2, 0, 0, 0), FM_BLACK)  # antenn
models.append(camp)

# ----------------------------------------------------------------------------
# Fordon
# ----------------------------------------------------------------------------


def camo_patches(m, cx, cy, z, sx, sy, n):
    """Oregelbundna fläckar i M90-liknande färger ovanpå en yta."""
    for _ in range(n):
        m.add(
            "box",
            (rng.uniform(0.3, 0.9), rng.uniform(0.15, 0.4), 0.01),
            (cx + rng.uniform(-sx, sx), cy + rng.uniform(-sy, sy), z, 0, 0, rng.uniform(0, 3.14)),
            FM_BROWN if rng.random() < 0.5 else FM_DARK,
            shadows=False,
        )


def track_unit(m, x0, length, width, gauge):
    """Ett bandpar (höger/vänster) centrerat på x0. Returnerar bandets topphöjd."""
    r = 0.33
    for side in (-1, 1):
        y = side * gauge / 2
        m.add("box", (length - 2 * r, width, 2 * r), (x0, y, r, 0, 0, 0), RUBBER, collide=True)
        for ex in (-1, 1):
            m.add("cyl", (r, width), (x0 + ex * (length / 2 - r), y, r, math.pi / 2, 0, 0), RUBBER, collide=True)
        # Bärhjul synliga på utsidan
        for k in range(4):
            wx = x0 - length / 2 + r + 0.2 + k * (length - 2 * r - 0.4) / 3
            m.add("cyl", (0.22, 0.04), (wx, y + side * (width / 2 + 0.01), 0.3, math.pi / 2, 0, 0), STEEL)
        # Stålgaller/klackar
        for k in range(10):
            gx = x0 - length / 2 + r + k * (length - 2 * r) / 9
            m.add("box", (0.06, width + 0.02, 0.02), (gx, y, 2 * r + 0.005, 0, 0, 0), STEEL, shadows=False)
    return 2 * r


def build_bv206(name, p):
    """Bandvagn 206: två bandgående vagnar sammankopplade med styrled."""
    m = Model(name, p)
    L1, L2, W, gauge = 3.3, 3.0, 0.62, 1.2
    body_w = 1.85
    # Främre vagn (hytt + motor), centrerad på x = +2.0
    fx = 2.0
    top = track_unit(m, fx, L1, W, gauge)
    m.add("box", (L1 - 0.2, body_w, 0.35), (fx, 0, top + 0.1, 0, 0, 0), FM_GREEN, collide=True)
    # Motorhuv sluttar framåt
    m.add("box", (0.95, body_w - 0.05, 0.45), (fx + 1.0, 0, top + 0.47, 0, 0.25, 0), FM_GREEN, collide=True)
    m.add("box", (0.4, body_w - 0.1, 0.35), (fx + 1.55, 0, top + 0.2, 0, -0.5, 0), FM_GREEN)
    # Hytt
    cab_h = 1.05
    cab_z = top + 0.27 + cab_h / 2
    m.add("box", (1.9, body_w, cab_h), (fx - 0.45, 0, cab_z, 0, 0, 0), FM_GREEN, collide=True)
    m.add("box", (1.95, body_w + 0.02, 0.05), (fx - 0.45, 0, cab_z + cab_h / 2 + 0.02, 0, 0, 0), FM_DARK)
    # Framruta (lutad) och sidorutor
    m.add("box", (0.05, body_w - 0.2, 0.5), (fx + 0.52, 0, cab_z + 0.18, 0, -0.3, 0), GLASS)
    for side in (-1, 1):
        m.add("box", (0.7, 0.02, 0.4), (fx - 0.05, side * (body_w / 2 + 0.005), cab_z + 0.2, 0, 0, 0), GLASS)
        m.add("box", (0.6, 0.02, 0.4), (fx - 0.95, side * (body_w / 2 + 0.005), cab_z + 0.2, 0, 0, 0), GLASS)
    # Strålkastare, takräcke, antenn
    for side in (-1, 1):
        m.add("cyl", (0.09, 0.06), (fx + 1.5, side * 0.65, top + 0.55, 0, math.pi / 2, 0), (0.8, 0.8, 0.7, 1))
    m.add("box", (1.5, 1.5, 0.04), (fx - 0.5, 0, cab_z + cab_h / 2 + 0.12, 0, 0, 0), FM_BLACK)
    m.add("cyl", (0.01, 2.2), (fx - 1.2, 0.8, cab_z + cab_h / 2 + 1.1, 0, 0, 0), FM_BLACK)
    camo_patches(m, fx - 0.45, 0, cab_z + cab_h / 2 + 0.05, 0.8, 0.7, 10)

    # Styrled mellan vagnarna
    m.add("box", (0.9, 0.35, 0.3), (fx - L1 / 2 - 0.3, 0, top + 0.1, 0, 0, 0), FM_BLACK)
    m.add("cyl", (0.2, 0.3), (fx - L1 / 2 - 0.3, 0, top + 0.1, 0, 0, 0), STEEL)

    # Bakre vagn (trupputrymme), centrerad på x = -2.0
    rx = -2.0
    track_unit(m, rx, L2, W, gauge)
    m.add("box", (L2 - 0.1, body_w, 0.35), (rx, 0, top + 0.1, 0, 0, 0), FM_GREEN, collide=True)
    rear_h = 1.2
    rz = top + 0.27 + rear_h / 2
    m.add("box", (L2 - 0.3, body_w, rear_h), (rx - 0.05, 0, rz, 0, 0, 0), FM_GREEN, collide=True)
    m.add("box", (L2 - 0.25, body_w + 0.02, 0.05), (rx - 0.05, 0, rz + rear_h / 2 + 0.02, 0, 0, 0), FM_DARK)
    for side in (-1, 1):
        for k in range(2):
            m.add("box", (0.55, 0.02, 0.35), (rx + 0.6 - k * 0.9, side * (body_w / 2 + 0.005), rz + 0.25, 0, 0, 0), GLASS)
    # Bakdörrar
    m.add("box", (0.02, 0.75, 0.9), (rx - L2 / 2 + 0.09, -0.42, rz - 0.05, 0, 0, 0), FM_DARK)
    m.add("box", (0.02, 0.75, 0.9), (rx - L2 / 2 + 0.09, 0.42, rz - 0.05, 0, 0, 0), FM_DARK)
    camo_patches(m, rx, 0, rz + rear_h / 2 + 0.05, 1.2, 0.7, 12)
    models.append(m)


def build_tgb40(name, p):
    """Terrängbil 40 (Scania SBA111): 4x4 med frambyggd hytt och kapellflak."""
    m = Model(name, p)
    wr, ww = 0.6, 0.45
    track = 2.1
    axles = (2.35, -1.6)
    # Hjul
    for ax in axles:
        for side in (-1, 1):
            m.add("cyl", (wr, ww), (ax, side * track / 2, wr, math.pi / 2, 0, 0), RUBBER, collide=True)
            m.add("cyl", (0.3, ww + 0.02), (ax, side * track / 2, wr, math.pi / 2, 0, 0), FM_DARK)
            # Mönster (klackar) på däcket
            for k in range(8):
                a = k * math.pi / 4
                m.add(
                    "box",
                    (0.12, ww + 0.02, 0.05),
                    (ax + math.cos(a) * wr, side * track / 2, wr + math.sin(a) * wr, 0, -a, 0),
                    RUBBER,
                    shadows=False,
                )
    # Ram och axlar
    m.add("box", (6.2, 0.9, 0.3), (0.3, 0, 1.0, 0, 0, 0), FM_BLACK, collide=True)
    for ax in axles:
        m.add("cyl", (0.12, track), (ax, 0, wr, math.pi / 2, 0, 0), FM_BLACK)
    # Stänkskärmar
    for ax in axles:
        for side in (-1, 1):
            m.add("box", (1.45, 0.55, 0.06), (ax, side * track / 2, 1.3, 0, 0, 0), FM_GREEN)
    # Frambyggd hytt
    cx, cw, ch = 2.35, 2.35, 1.55
    cz = 1.25 + ch / 2
    m.add("box", (1.9, cw, ch), (cx, 0, cz, 0, 0, 0), FM_GREEN, collide=True)
    m.add("box", (0.25, cw - 0.3, 0.45), (cx + 1.05, 0, 1.3, 0, 0, 0), FM_DARK)  # kylargrill
    m.add("box", (0.2, cw + 0.2, 0.2), (cx + 1.15, 0, 1.0, 0, 0, 0), FM_BLACK)   # stötfångare
    m.add("box", (0.05, cw - 0.2, 0.65), (cx + 0.96, 0, cz + 0.35, 0, -0.08, 0), GLASS)
    for side in (-1, 1):
        m.add("box", (0.8, 0.02, 0.55), (cx + 0.3, side * (cw / 2 + 0.005), cz + 0.3, 0, 0, 0), GLASS)
        m.add("box", (0.05, 0.3, 0.35), (cx + 1.0, side * (cw / 2 + 0.2), cz + 0.3, 0, 0, 0), FM_BLACK)  # backspegel
        m.add("cyl", (0.11, 0.08), (cx + 1.12, side * 0.9, 1.55, 0, math.pi / 2, 0), (0.8, 0.8, 0.7, 1))
    m.add("box", (1.95, cw + 0.02, 0.06), (cx, 0, cz + ch / 2 + 0.03, 0, 0, 0), FM_DARK)
    camo_patches(m, cx, 0, cz + ch / 2 + 0.07, 0.8, 1.0, 10)
    # Flak med kapell på bågar
    bx, bl, bw = -1.0, 4.3, 2.4
    m.add("box", (bl, bw, 0.15), (bx, 0, 1.25, 0, 0, 0), FM_GREEN, collide=True)
    for side in (-1, 1):
        m.add("box", (bl, 0.05, 0.5), (bx, side * bw / 2, 1.55, 0, 0, 0), FM_GREEN)
    m.add("box", (0.05, bw, 0.5), (bx - bl / 2, 0, 1.55, 0, 0, 0), FM_GREEN)
    # Kapell: box + halvcylinder-tak
    m.add("box", (bl - 0.05, bw - 0.05, 1.0), (bx, 0, 2.3, 0, 0, 0), CANVAS, collide=True)
    m.add("ell", ((bl - 0.05) / 2, (bw - 0.05) / 2, 0.35), (bx, 0, 2.8, 0, 0, 0), CANVAS)
    for k in range(4):
        m.add("box", (0.06, bw, 0.02), (bx - bl / 2 + 0.4 + k * (bl - 0.8) / 3, 0, 3.1, 0, 0, 0), TENT_DARK, shadows=False)
    m.add("box", (0.02, bw - 0.3, 0.9), (bx - bl / 2 - 0.01, 0, 2.25, 0, 0, 0), TENT_DARK)
    # Reservhjul bakom hytten, avgasrör
    m.add("cyl", (0.55, 0.4), (cx - 1.15, 0, 2.4, 0, math.pi / 2, 0), RUBBER)
    m.add("cyl", (0.06, 1.8), (cx - 1.0, 1.05, 2.4, 0, 0, 0), STEEL)
    models.append(m)


# Bv 206 på uppställningsplatsen, Tgb 40 bredvid, en till Bv 206 ute på vägen
build_bv206("bv206_1", (10, -13, 0, 0, 0, 1.45))
build_tgb40("tgb40_1", (17, -14, 0, 0, 0, 1.6))
_rx = -40.0
_ryaw = math.atan2(road_y(_rx + 1) - road_y(_rx - 1), 2)
build_bv206("bv206_2", (_rx, road_y(_rx) + 1.1, 0, 0, 0, _ryaw))

# ----------------------------------------------------------------------------
# Skriv SDF
# ----------------------------------------------------------------------------
HEADER = """<?xml version="1.0" ?>
<!--
  GENERERAD FIL - redigera inte för hand.
  Källa: worlds/generate_hive_base.py  (kör: python3 worlds/generate_hive_base.py)

  Militärt tältläger i svensk barrskog: fem tält 20, grusväg, Bv 206 och Tgb 40.
  Träden läses från /workspace/worlds/trees (repot monterat i containern), resten är SDF-primitiver.
-->
<sdf version="1.11">
  <world name="{world}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"></plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"></plugin>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"></plugin>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"></plugin>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"></plugin>
    <plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed"></plugin>
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"></plugin>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"></plugin>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"></plugin>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.55 0.58 0.6</ambient>
      <background>0.62 0.72 0.82</background>
      <sky></sky>
      <shadows>true</shadows>
    </scene>

    <!-- Låg nordisk sol -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 50 0 0 0</pose>
      <diffuse>1 0.95 0.85 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.6 0.4 -0.55</direction>
    </light>

"""

FOOTER = """
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
  </world>
</sdf>
"""

header = HEADER.replace("{world}", WORLD_NAME)
if FOREST:
    header = header.replace(
        "Militärt tältläger i svensk barrskog: fem tält 20, grusväg, Bv 206 och Tgb 40.",
        "hive_base med glesare skog, ett tätt bestånd, en skogsväg, en sjö och lågdetaljerad\n"
        "  skog ut till 500 m (worlds/hive_forest/). Genereras med --forest.").replace(
        "python3 worlds/generate_hive_base.py)", "python3 worlds/generate_hive_base.py --forest)")
OUT.write_text(header + "".join(m.sdf() for m in models) + FOOTER)
extra = f", {outer_trees} low-detail trees in {OUTER_DIR}" if FOREST else ""
print(f"Wrote {OUT} ({placed - removed} trees, {sum(m.n for m in models)} parts{extra})")
