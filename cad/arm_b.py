"""
Conceito B — braço INDUSTRIAL (facetado, laranja + grafite) com garra
paralela de pinhão e cremalheira.

Mantém os referenciais das juntas e a arquitetura das juntas do modelo
funcional (berços, garfo com pivô M3, placa do horn separada) e troca a
carenagem: base octogonal, torre com bochechas, elos em caixa facetada,
punho carenado e garra paralela.
"""
import math
import numpy as np
import cadquery as cq

import arm
from arm import (box, cyl, fuse, cut, apply, M, T, Rx, Ry, Rz, make_cradle, make_sg90,
                 servo_pitch_frame, servo_roll_frame, servo_base_frame, gear_points,
                 CR_BACK, HZ, SHOULDER_FRAME, Z_J2, TT_Z0, TT_Z1, RING_TOP, WR_X0, GRIP_X0)
from params import *  # noqa

# ------------------------------------------------------------- estilo ----
OCT_A = 13.0          # apótema do octógono nas juntas dos elos
LINK_HB = 11.0        # meia-altura do elo junto à ponte
CH = 1.0              # chanfro das arestas externas
CAP_D, CAP_T = 20.0, 3.0      # tampas de junta (grafite)
CAP_RECESS = 0.8
CHEEK_IN, CHEEK_OUT = 25.5, 30.0   # bochechas da torre (|y|)
TURRET_TOP = 40.0
BASE_HOLE = (25.0, -20.0)      # passagem de cabos base -> gabinete

# garra
GX6 = GRIP_X0 + 6.0           # fundo do servo 6 (63.5)
P_M, P_Z = 1.25, 16           # pinhão
P_RP = P_M * P_Z / 2          # 10
P_X0, P_X1 = GX6 + HORN_Z0, GX6 + HORN_Z0 + 5.0      # pinhão em x
R_X0, R_X1 = P_X0 + 0.1, P_X1 - 0.1                  # cremalheiras em x
BAR_Z0, BAR_Z1 = 15.6, 19.6
RACK_TOP = 15.4
G0 = 0.5                      # meia folga com a garra fechada
G_MAX = 15.5                  # meia abertura máxima
JAW_X0, JAW_X1 = GX6 + 38.0, GX6 + 66.0
HOUSE_Y, HOUSE_Z0, HOUSE_Z1 = 13.0, -26.0, 15.0


# ------------------------------------------------------------ helpers ----
def hull2d(pts):
    pts = sorted(set((round(x, 4), round(y, 4)) for x, y in pts))
    def cross(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0: hi.pop()
        hi.append(p)
    h = lo[:-1] + hi[:-1]
    # remove vértices quase colineares e arestas curtas (o chanfro falha nelas)
    changed = True
    while changed and len(h) > 3:
        changed = False
        for i in range(len(h)):
            a, b, c = h[i - 1], h[i], h[(i + 1) % len(h)]
            if abs(cross(a, b, c)) < 0.5 or math.dist(a, b) < 1.5:
                h.pop(i); changed = True; break
    return h


def octagon(cx, cz, a):
    r = a / math.cos(math.pi / 8)
    return [(cx + r * math.cos(math.pi / 8 + k * math.pi / 4), cz + r * math.sin(math.pi / 8 + k * math.pi / 4))
            for k in range(8)]


def chamfer_rect(x0, x1, z0, z1, c):
    return [(x0 + c, z0), (x1 - c, z0), (x1, z0 + c), (x1, z1 - c), (x1 - c, z1), (x0 + c, z1), (x0, z1 - c), (x0, z0 + c)]


def plate_xz(pts, y0, y1, chamfer_side=None, ch=CH):
    """Polígono (x,z) extrudado em y de y0 a y1. chamfer_side: 'min'|'max'|'both'|None."""
    wp = cq.Workplane("XZ").polyline(pts).close().extrude(y1 - y0)   # y em [-(y1-y0), 0]
    for side, sel in (("min", "<Y"), ("max", ">Y")):
        if chamfer_side in (side, "both"):
            for c in (ch, ch * 0.6, ch * 0.3):
                try:
                    wp = wp.faces(sel).edges().chamfer(c); break
                except Exception:
                    continue
    return wp.val().translate(cq.Vector(0, y1, 0))


def prism_xy(pts, z0, z1, ch=None):
    wp = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
    if ch:
        wp = wp.edges("not |Z").chamfer(ch)
    return wp.val()


def prism_yz(pts, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0).val()


def cbox(x0, x1, y0, y1, z0, z1, c):
    """Caixa com todas as arestas chanfradas."""
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).edges().chamfer(c).val() \
        .translate(cq.Vector((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def servo_pocket(frame, z1=40):
    return apply(box(-BODY_L / 2 - CLR, BODY_L / 2 + CLR, -BODY_W / 2 - CLR, BODY_W / 2 + CLR, 0, z1), frame)


def cap_recess(x, z, y_face, inward):
    """Rebaixo da tampa de junta numa face externa em y = y_face (inward = +1 ou -1)."""
    return cyl(CAP_D / 2 + 0.2, (x, y_face - inward * 0.01, z), (x, y_face + inward * CAP_RECESS, z))


# ---------------------------------------------------------- elos (pitch) --
def link_profile(x_end, hb=LINK_HB):
    return hull2d(octagon(0, 0, OCT_A) + chamfer_rect(x_end - 6, x_end, -hb, hb, 2.0))


def make_link_A(L):
    xb0, xb1 = L - 30.0, L + CR_BACK
    plate = plate_xz(link_profile(L - 16.5), -HALF_W, -Y_IN, "min")
    # caixa entre as placas (seção oca, fechada pela placa B)
    prof = link_profile(xb1)
    core = plate_xz(prof, -Y_IN - 0.01, Y_IN).intersect(box(18.5, xb1, -30, 30, -30, 30))
    inner = cq.Workplane("XZ").polyline(prof).close().offset2D(-2.5).extrude(2 * Y_IN + 2).val() \
        .translate(cq.Vector(0, Y_IN + 1, 0)).intersect(box(21.0, xb0, -Y_IN, Y_IN + 1, -30, 30))
    fill = box(L + CR_BACK, L - 12.0, -Y_IN - 0.01, (-FLOOR - Z_MID) + 0.5, -HZ, HZ)
    cradle = apply(make_cradle(boss=True, slots=("front_wall", "back_floor")), servo_pitch_frame(L))
    glue = box(L + CR_BACK - 0.4, L + CR_BACK + 0.6, -FLOOR - Z_MID, TAB_Z - Z_MID, -HZ, HZ)
    body = fuse(plate, cut(core, inner), fill, cradle, glue)
    pin = BODY_L / 2 + CLR
    tools = [servo_pocket(servo_pitch_frame(L)),
             apply(box(-pin, -pin + 4, -2.5, 2.5, -20, 0.1), servo_pitch_frame(L)),
             cyl(CLEAR_M3 / 2, (0, -HALF_W - 1, 0), (0, -Y_IN + 1, 0)),
             cap_recess(0, 0, -HALF_W, +1)]
    tools += [cyl(PILOT_M3 / 2, ((xb0 + xb1) / 2, Y_IN + 0.1, zz), ((xb0 + xb1) / 2, Y_IN - 10, zz)) for zz in (-6, 6)]
    tools += canaleta_pilots(CAN_LINK[2])
    return cut(body, *tools)


def make_link_B(x_end, xm, hb=LINK_HB):
    plate = plate_xz(link_profile(x_end, hb), Y_IN, HALF_W, "max")
    pocket = apply(arm.horn_pocket(), M(T(0, Y_IN, 0), Rx(-90)))
    screws = [cyl(CLEAR_M3 / 2, (xm, Y_IN - 1, zz), (xm, HALF_W + 1, zz)) for zz in (-6, 6)]
    heads = [cyl(3.1, (xm, HALF_W - 1.6, zz), (xm, HALF_W + 1, zz)) for zz in (-6, 6)]
    return cut(plate, pocket, *screws, *heads, cap_recess(0, 0, HALF_W, -1))


def link_B_params(L):
    xb0, xb1 = L - 30.0, L + CR_BACK
    return xb1, (xb0 + xb1) / 2


# -------------------------------------------------------------- punho -----
WR_XB0, WR_XB1 = arm.WR_XB0, arm.WR_XB1
ROLL_FRAME = servo_roll_frame(WR_X0)


def make_wrist_A():
    plate = plate_xz(link_profile(WR_XB1), -HALF_W, -Y_IN, "min")
    prof = link_profile(WR_XB1)
    core = plate_xz(prof, -Y_IN - 0.01, Y_IN).intersect(box(WR_XB0, WR_XB1 + 0.5, -30, 30, -30, 30))
    # carenagem do servo de roll: caixa facetada, aberta na frente no contorno das abas
    hx0, hx1 = WR_X0 - FLOOR, WR_X0 + TAB_Z + 6.0
    house = cbox(hx0, hx1, -12, 12, -27, 15, 2.5)
    body = fuse(plate, core, house, cable_arch(36.0, 0.0, -27.0, down=True))
    tools = [
        servo_pocket(ROLL_FRAME),
        apply(box(-TAB_L / 2 - 0.4, TAB_L / 2 + 0.4, -BODY_W / 2 - 0.4, BODY_W / 2 + 0.4, TAB_Z, 40), ROLL_FRAME),
        cyl(CLEAR_M3 / 2, (0, -HALF_W - 1, 0), (0, -Y_IN + 1, 0)),
        cap_recess(0, 0, -HALF_W, +1),
    ]
    tools += [apply(cyl(PILOT_M2 / 2, (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z - 8), (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z + 1)), ROLL_FRAME)
              for sx in (-1, 1)]
    pin = BODY_L / 2 + CLR
    tools += [apply(box(pin - 0.2, CRADLE_X + 5, -2.5, 2.5, 0, 6), ROLL_FRAME),      # saída de cabo (cima)
              apply(box(-CRADLE_X - 5, -pin + 0.2, -2.5, 2.5, 0, 6), ROLL_FRAME)]    # saída de cabo (baixo)
    xm = (WR_XB0 + WR_XB1) / 2
    tools += [cyl(PILOT_M3 / 2, (xm, Y_IN + 0.1, zz), (xm, Y_IN - 10, zz)) for zz in (-6, 6)]
    tools += canaleta_pilots(CAN_WRIST[2])
    return cut(body, *tools)


def make_wrist_B():
    return make_link_B(WR_XB1, (WR_XB0 + WR_XB1) / 2)


# ------------------------------------------------------------ base/torre --
def make_base():
    plinth = prism_xy(octagon(0, 0, 54), -FLOOR, 3.5, ch=1.5)
    body = prism_xy(octagon(0, 0, 45.5), -FLOOR, RING_TOP)
    body = cq.Workplane().add(body).faces(">Z").edges().chamfer(2.0).val()
    cradle = apply(make_cradle(boss=False, slots=("front_wall", "back_wall")), servo_base_frame())
    shell = cut(fuse(plinth, body),
                cyl(42.0, (0, 0, 0), (0, 0, RING_TOP - 3)),
                cyl(BASE_RING_R_IN, (0, 0, RING_TOP - 4), (0, 0, RING_TOP + 1)))
    tools = [servo_pocket(servo_base_frame()), cyl(7.0, (BASE_HOLE[0], BASE_HOLE[1], -5), (BASE_HOLE[0], BASE_HOLE[1], 1))]
    for a in (45, 135, 225, 315):
        c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
        tools.append(cyl(CLEAR_M3 / 2, (50 * c, 50 * s_, -5), (50 * c, 50 * s_, 6)))
        tools.append(cyl(3.2, (50 * c, 50 * s_, 0.5), (50 * c, 50 * s_, 6)))
    return cut(fuse(shell, cradle), *tools)


TURRET_FOOT = [(-38, -19), (-27, -30), (15, -30), (26, -19), (26, 19), (15, 30), (-27, 30), (-38, 19)]


def cheek_profile():
    sx = SHOULDER_X
    return hull2d(octagon(sx, Z_J2, 15.0) + chamfer_rect(sx - 13, sx + 21, TT_Z1 - 0.5, TURRET_TOP, 3.0))


def make_turntable():
    disc = cyl(TT_R, (0, 0, TT_Z0), (0, 0, TT_Z1))
    block = prism_xy(TURRET_FOOT, TT_Z1 - 0.5, TURRET_TOP)
    block = cq.Workplane().add(block).faces(">Z").edges().chamfer(2.5).val()
    cheeks = [plate_xz(cheek_profile(), CHEEK_IN, CHEEK_OUT, "max"),
              plate_xz(cheek_profile(), -CHEEK_OUT, -CHEEK_IN, "min")]
    cradle = apply(make_cradle(boss=True, slots=("front_wall", "back_floor")), M(SHOULDER_FRAME, servo_pitch_frame(0)))
    body = fuse(disc, block, *cheeks, cradle)
    fr = M(SHOULDER_FRAME, servo_pitch_frame(0))
    pin = BODY_L / 2 + CLR
    tools = [apply(arm.horn_pocket(), T(0, 0, TT_Z0)),
             cyl(ACCESS_D / 2, (0, 0, TT_Z0), (0, 0, TURRET_TOP + 1)),
             servo_pocket(fr),
             apply(box(-TAB_L / 2 - 0.4, TAB_L / 2 + 0.4, -BODY_W / 2 - 0.4, BODY_W / 2 + 0.4, TAB_Z, 23), fr),
             apply(box(-pin, -pin + 4, -2.5, 2.5, -7, 0.1), fr),
             box(SHOULDER_X - 6, SHOULDER_X + 6, -25.0, -18.5, TT_Z0 - 1, TURRET_TOP + 1),   # canal dos cabos
             cyl(4.0, (SHOULDER_X, CHEEK_IN - 1, Z_J2), (SHOULDER_X, CHEEK_OUT + 1, Z_J2)),
             cyl(4.0, (SHOULDER_X, -CHEEK_OUT - 1, Z_J2), (SHOULDER_X, -CHEEK_IN + 1, Z_J2)),
             cap_recess(SHOULDER_X, Z_J2, CHEEK_OUT, -1),
             cap_recess(SHOULDER_X, Z_J2, -CHEEK_OUT, +1)]
    return cut(body, *tools)


def make_cap():
    """Tampa de junta (grafite), local: disco no plano XY, face de assento em z = 0."""
    disc = cq.Workplane("XY").circle(CAP_D / 2).extrude(CAP_T).faces(">Z").edges().chamfer(0.8).val()
    bolts = [cyl(1.1, (6.5 * math.cos(a), 6.5 * math.sin(a), CAP_T - 0.6), (6.5 * math.cos(a), 6.5 * math.sin(a), CAP_T + 1))
             for a in [math.pi / 4 + k * math.pi / 2 for k in range(4)]]
    return cut(disc, cyl(3.25, (0, 0, -0.1), (0, 0, 1.8)), *bolts)


# ---------------------------------------------------------------- garra ---
SERVO6_FRAME = servo_roll_frame(GX6)   # mesmo arranjo do servo de roll: eixo em +X, centrado


def make_gripper_body():
    """Corpo da garra (grafite): fundo no horn do roll + carcaça do servo 6."""
    x1 = GX6 + TAB_Z
    house = fuse(cbox(GRIP_X0, x1, -HOUSE_Y, HOUSE_Y, HOUSE_Z0, HOUSE_Z1, 2.5),
                 cable_arch(73.5, 0.0, HOUSE_Z0, down=True))
    pocket_horn = apply(arm.horn_pocket(), M(T(GRIP_X0, 0, 0), Ry(90), Rz(0)))   # braço do horn para -Z
    tools = [pocket_horn, servo_pocket(SERVO6_FRAME)]
    pin = BODY_L / 2 + CLR
    tools += [apply(cyl(PILOT_M2 / 2, (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z - 8), (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z + 1)), SERVO6_FRAME)
              for sx in (-1, 1)]
    tools += [apply(box(-CRADLE_X - 5, -pin + 0.2, -2.5, 2.5, 0, 6), SERVO6_FRAME)]   # saída do cabo
    tools += [cyl(0.8, (x1 + 0.1, yy, zz), (x1 - 8, yy, zz)) for yy in (-10, 10) for zz in (-22, 11)]
    return cut(house, *tools)


def make_gripper_cap():
    """Guia das cremalheiras (grafite): tampa sobre o topo do servo 6 com barras guia."""
    x0, x1 = GX6 + TAB_Z, R_X1 + 0.7
    wall0, wall1 = GX6 + 26.9, GX6 + 29.7
    blk = cbox(x0, x1, -HOUSE_Y, HOUSE_Y, HOUSE_Z0, BAR_Z1, 2.0)
    bars = [cbox(wall0, x1, -25, 25, BAR_Z0, BAR_Z1, 1.0),
            cbox(wall0, x1, -25, 25, -BAR_Z1, -BAR_Z0, 1.0)]
    body = fuse(blk, *bars)
    xm = (R_X0 + R_X1) / 2
    tools = [
        box(wall1, x1 + 1, -30, 30, -BAR_Z0, BAR_Z0),                       # canal das cremalheiras
        apply(box(-BODY_L / 2 - CLR, BODY_L / 2 + CLR, -BODY_W / 2 - CLR, BODY_W / 2 + CLR, TAB_Z - 0.1, BODY_H + 0.3), SERVO6_FRAME),
        apply(box(-TAB_L / 2 - 0.4, TAB_L / 2 + 0.4, -BODY_W / 2 - 0.4, BODY_W / 2 + 0.4, TAB_Z - 0.1, TAB_Z + TAB_T + 1.2), SERVO6_FRAME),
        cyl(BOSS_D / 2 + 0.3, (wall0 - 4, 0, 0), (wall0 + 0.01, 0, 0)),
        cyl(4.0, (wall0 - 1, 0, 0), (wall1 + 1, 0, 0)),
        box(xm - 1.4, xm + 1.4, -30, 30, BAR_Z0 - 0.1, 17.2),               # ranhura superior
        box(xm - 1.4, xm + 1.4, -30, 30, -17.2, -BAR_Z0 + 0.1),             # ranhura inferior
    ]
    tools += [cyl(1.1, (x0 - 0.1, yy, zz), (x0 + 30, yy, zz)) for yy in (-10, 10) for zz in (-22, 11)]
    tools += [cyl(2.2, (x0 + 4, yy, zz), (x0 + 30, yy, zz)) for yy in (-10, 10) for zz in (-22, 11)]
    # cavidade sob a base do bloco (abas do servo e cabos) já é coberta pela carcaça
    return cut(body, *tools)


def make_pinion():
    """Pinhão m1,25 z16 no horn do servo 6 (horn de 1 braço CORTADO a 7 mm). Local: eixo X, face traseira em x=0."""
    g = prism_yz(gear_points(z=P_Z, m=P_M), 0, P_X1 - P_X0)
    hub = cyl(3.75 + 0.25, (-0.01, 0, 0), (1.6, 0, 0))
    w0, w1 = HORN_W_HUB / 2, 3.1
    arm_ = prism_yz([(-w0, 0), (w0, 0), (w1, -7.0), (-w1, -7.0)], -0.01, 1.6)
    tip = cyl(w1, (-0.01, 0, -7.0), (1.6, 0, -7.0))
    access = cyl(ACCESS_D / 2 - 0.4, (-1, 0, 0), (10, 0, 0))
    return cut(g, hub, arm_, tip, access)


def _rack_teeth(sign, y0, y1):
    """Dentes trapezoidais (20°) no plano YZ. sign=+1: cremalheira de cima (dentes para -Z)."""
    p = math.pi * P_M
    t2 = (p / 2 - GEAR_BACKLASH) / 2
    ha, hf = P_M, 1.25 * P_M
    tan = math.tan(math.radians(20))
    z_tip, z_root = sign * (P_RP - ha), sign * (P_RP + hf)
    k0 = math.floor(y0 / p) - 1
    teeth = []
    k = k0
    while True:
        yc = p / 2 + k * p                # vão centrado em y = 0 com a garra fechada
        if yc - p / 2 > y1:
            break
        if yc + p / 2 >= y0:
            pts = [(yc - t2 - hf * tan, z_root), (yc + t2 + hf * tan, z_root),
                   (yc + t2 - ha * tan, z_tip), (yc - t2 + ha * tan, z_tip)]
            teeth.append(prism_yz(pts, R_X0, R_X1))
        k += 1
    return fuse(*teeth).intersect(box(R_X0 - 1, R_X1 + 1, y0, y1, -40, 40))


def make_jaw(sign):
    """Cremalheira + haste + mandíbula numa peça, modelada na posição FECHADA
    (face de pega em y = ±G0). sign=+1: cremalheira de cima, mandíbula em +y."""
    s = sign
    ya, yb = (G0 - 24.0, G0 + 6.0) if s > 0 else (-G0 - 6.0, -G0 + 24.0)
    zr0, zr1 = sorted((s * (P_RP + 1.25 * P_M - 0.05), s * RACK_TOP))
    body = box(R_X0, R_X1, ya, yb, zr0, zr1)
    xm = (R_X0 + R_X1) / 2
    rib = box(xm - 1.2, xm + 1.2, ya, yb, *sorted((s * (RACK_TOP - 0.01), s * 16.9)))
    teeth = _rack_teeth(s, ya, yb)
    yj0, yj1 = (G0, G0 + 4.0) if s > 0 else (-G0 - 4.0, -G0)
    stem = box(R_X1 - 0.5, JAW_X0 + 0.5, yj0, yj1, *sorted((s * 12.0, s * 15.0)))
    jaw_pts = [(JAW_X0, -15), (JAW_X1 - 6, -15), (JAW_X1, -9), (JAW_X1, 9), (JAW_X1 - 6, 15), (JAW_X0, 15)]
    jaw = plate_xz(jaw_pts, yj0, yj1, "max" if s > 0 else "min", 0.6)
    face = yj0 if s > 0 else yj1
    grooves = [box(x, x + 1.0, face - 0.6, face + 0.6, -13, 13) for x in (JAW_X0 + 12, JAW_X0 + 16, JAW_X0 + 20)]
    return cut(fuse(body, rib, teeth, stem, jaw), *grooves)


# --------------------------------------------------------------- montagem --
PARTS = {}


def parts():
    if not PARTS:
        xb1, xm = link_B_params(L2)
        xb1_3, xm_3 = link_B_params(L3)
        PARTS.update(
            base=make_base(), turntable=make_turntable(),
            link2_A=make_link_A(L2), link2_B=make_link_B(xb1, xm),
            link3_A=make_link_A(L3), link3_B=make_link_B(xb1_3, xm_3),
            wrist_A=make_wrist_A(), wrist_B=make_wrist_B(),
            gripper_body=make_gripper_body(), gripper_cap=make_gripper_cap(),
            pinion=make_pinion(), jaw_A=make_jaw(+1), jaw_B=make_jaw(-1),
            cap=make_cap(), sg90=make_sg90(), horn=arm.make_horn_visual(),
            cabinet_tray=make_cabinet_tray(), cabinet_lid=make_cabinet_lid(),
            canaleta=make_canaleta(*CAN_LINK), canaleta_punho=make_canaleta(*CAN_WRIST),
            esp32=make_esp32(), pca9685=make_pca9685(), xl4015=make_xl4015(), painel=make_panel_parts(),
        )
    return PARTS


def frames(q):
    """q = [base, ombro, cotovelo, punho_pitch, punho_roll (graus), abertura (mm por dedo, 0..15)]."""
    q1, q2, q3, q4, q5, op = q
    g = G0 + max(0.0, min(G_MAX - G0, op))
    th = math.degrees((g - G0) / P_RP)
    F = {}
    F["base"] = np.eye(4)
    F["T1"] = Rz(q1)
    F["L2"] = M(F["T1"], T(SHOULDER_X, 0, Z_J2), Ry(-90 + q2))
    F["L3"] = M(F["L2"], T(L2, 0, 0), Ry(q3))
    F["L4"] = M(F["L3"], T(L3, 0, 0), Ry(q4))
    F["G"] = M(F["L4"], Rx(q5))
    F["jA"] = M(F["G"], T(0, g - G0, 0))
    F["jB"] = M(F["G"], T(0, -(g - G0), 0))
    F["pin"] = M(F["G"], T(P_X0, 0, 0), Rx(-th))
    return F


def cap_frame(x, z, y_face, outward):
    """Tampa assentada no rebaixo da face y_face; outward = +1 (face +y) ou -1."""
    seat = y_face - outward * CAP_RECESS
    R = Rx(-90) if outward > 0 else Rx(90)
    return M(T(x, seat, z), R)


# (nome, peça, frame pai, transformação estática, cor)
def objects():
    xs = SHOULDER_X
    O = [
        ("base", "base", "base", np.eye(4), "graphite"),
        ("turntable", "turntable", "T1", np.eye(4), "orange"),
        ("link2_A", "link2_A", "L2", np.eye(4), "orange"),
        ("link2_B", "link2_B", "L2", np.eye(4), "orange"),
        ("link3_A", "link3_A", "L3", np.eye(4), "orange"),
        ("link3_B", "link3_B", "L3", np.eye(4), "orange"),
        ("wrist_A", "wrist_A", "L4", np.eye(4), "orange"),
        ("wrist_B", "wrist_B", "L4", np.eye(4), "orange"),
        ("gripper_body", "gripper_body", "G", np.eye(4), "graphite"),
        ("gripper_cap", "gripper_cap", "G", np.eye(4), "graphite"),
        ("pinion", "pinion", "pin", np.eye(4), "steel"),
        ("jaw_A", "jaw_A", "jA", np.eye(4), "steel"),
        ("jaw_B", "jaw_B", "jB", np.eye(4), "steel"),
        ("servo1", "sg90", "base", servo_base_frame(), "servo"),
        ("servo2", "sg90", "T1", M(SHOULDER_FRAME, servo_pitch_frame(0)), "servo"),
        ("servo3", "sg90", "L2", servo_pitch_frame(L2), "servo"),
        ("servo4", "sg90", "L3", servo_pitch_frame(L3), "servo"),
        ("servo5", "sg90", "L4", ROLL_FRAME, "servo"),
        ("servo6", "sg90", "G", SERVO6_FRAME, "servo"),
        ("horn1", "horn", "T1", T(0, 0, HORN_Z0), "horn"),
        ("horn2", "horn", "L2", M(T(0, Y_IN, 0), Rx(-90)), "horn"),
        ("horn3", "horn", "L3", M(T(0, Y_IN, 0), Rx(-90)), "horn"),
        ("horn4", "horn", "L4", M(T(0, Y_IN, 0), Rx(-90)), "horn"),
        ("horn5", "horn", "G", M(T(GRIP_X0, 0, 0), Ry(90)), "horn"),
    ]
    caps = [("cap_ch_p", "T1", cap_frame(xs, Z_J2, CHEEK_OUT, +1)), ("cap_ch_n", "T1", cap_frame(xs, Z_J2, -CHEEK_OUT, -1))]
    for fr in ("L2", "L3", "L4"):
        caps += [(f"cap_{fr}_p", fr, cap_frame(0, 0, HALF_W, +1)), (f"cap_{fr}_n", fr, cap_frame(0, 0, -HALF_W, -1))]
    O += [(n, "cap", p, m, "graphite") for n, p, m in caps]
    O += [("cabinet_tray", "cabinet_tray", "base", np.eye(4), "graphite"),
          ("cabinet_lid", "cabinet_lid", "base", np.eye(4), "orange"),
          ("canaleta_L2", "canaleta", "L2", np.eye(4), "graphite"),
          ("canaleta_L3", "canaleta", "L3", np.eye(4), "graphite"),
          ("canaleta_punho", "canaleta_punho", "L4", np.eye(4), "graphite"),
          ("esp32", "esp32", "base", np.eye(4), "pcb_dark"),
          ("pca9685", "pca9685", "base", np.eye(4), "pcb_blue"),
          ("xl4015", "xl4015", "base", np.eye(4), "pcb_blue"),
          ("painel", "painel", "base", np.eye(4), "steel")]
    return O


def assemble(q, with_horns=True):
    P = parts(); F = frames(q)
    out = []
    for n, part, parent, mat, color in objects():
        if color == "horn" and not with_horns:
            continue
        out.append((n, apply(P[part], M(F[parent], mat)), color))
    return out


# =====================================================================
#  BASE-GABINETE, CANALETAS E PASSA-CABOS (opção 1 de eletrônica)
# =====================================================================
CAB_X, CAB_Y = 80.0, 60.0             # meia-extensão do gabinete (160 x 120)
CAB_Z0, LID_Z0, LID_Z1 = -42.5, -5.5, -FLOOR   # fundo, base da tampa, topo da tampa (= fundo do plinto)
CAB_W = 2.5                           # parede
CAB_FLOOR_TOP = CAB_Z0 + 2.5          # -40
CORNERS = [(sx * 72.5, sy * 52.5) for sx in (-1, 1) for sy in (-1, 1)]

# placas (posição no gabinete, referencial da base)
ESP_L, ESP_W, ESP_Z = 51.8, 28.2, -29.0        # ESP32 DevKit V1 30 pinos, fundo da PCB em z
ESP_X0, ESP_Y0 = -75.0, 5.9                    # canto traseiro (lado do USB) da PCB
PCA_L, PCA_W = 62.5, 25.4
PCA_X0, PCA_Y0 = -10.0, -55.4
PCA_HOLES = (56.2, 19.05)                      # furação M2.5 (confira na sua placa)
PCA_STANDOFF = 6.0
XL_L, XL_W = 51.0, 26.3                        # step-down XL4015
XL_X0, XL_Y0 = -10.0, 29.5
JACK = (-40.0, -22.0)                          # (y, z) do plugue P4 no painel traseiro
SWITCH = (-18.0, -22.0)                        # (y, z) da chave gangorra KCD11 (furo 10 x 15)
USB = (20.0, -26.0)                            # (y, z) da janela do micro-USB do ESP32


def make_cabinet_tray():
    shell = cq.Workplane("XY").box(2 * CAB_X, 2 * CAB_Y, LID_Z0 - CAB_Z0).edges("|Z or <Z").chamfer(2.5).val() \
        .translate(cq.Vector(0, 0, (CAB_Z0 + LID_Z0) / 2))
    inner = box(-CAB_X + CAB_W, CAB_X - CAB_W, -CAB_Y + CAB_W, CAB_Y - CAB_W, CAB_FLOOR_TOP, LID_Z0 + 1)
    body = cut(shell, inner)
    adds = [cyl(4.5, (x, y, CAB_FLOOR_TOP - 0.1), (x, y, LID_Z0)) for x, y in CORNERS]
    # ESP32: 4 postes de canto com aba de encosto
    for cx in (ESP_X0, ESP_X0 + ESP_L):
        for cy in (ESP_Y0, ESP_Y0 + ESP_W):
            sx = 1 if cx == ESP_X0 else -1
            sy = 1 if cy == ESP_Y0 else -1
            adds.append(box(*sorted((cx, cx + sx * 4)), *sorted((cy, cy + sy * 4)), CAB_FLOOR_TOP - 0.1, ESP_Z))
            adds.append(box(*sorted((cx, cx - sx * 1.4)), *sorted((cy - sy * 0.0, cy + sy * 4)), CAB_FLOOR_TOP - 0.1, ESP_Z + 3))
    # PCA9685: espaçadores
    pcx, pcy = PCA_X0 + PCA_L / 2, PCA_Y0 + PCA_W / 2
    pca_pts = [(pcx + sx * PCA_HOLES[0] / 2, pcy + sy * PCA_HOLES[1] / 2) for sx in (-1, 1) for sy in (-1, 1)]
    adds += [cyl(2.75, (x, y, CAB_FLOOR_TOP - 0.1), (x, y, CAB_FLOOR_TOP + PCA_STANDOFF)) for x, y in pca_pts]
    # XL4015: berço baixo (sapatas + mureta lateral)
    for x in (XL_X0 + 3, XL_X0 + XL_L - 3):
        for y in (XL_Y0 + 3, XL_Y0 + XL_W - 3):
            adds.append(box(x - 2.5, x + 2.5, y - 2.5, y + 2.5, CAB_FLOOR_TOP - 0.1, CAB_FLOOR_TOP + 2))
    for y0 in (XL_Y0 - 1.7, XL_Y0 + XL_W + 0.5):
        adds.append(box(XL_X0 + 8, XL_X0 + XL_L - 8, y0, y0 + 1.2, CAB_FLOOR_TOP - 0.1, CAB_FLOOR_TOP + 6))
    body = fuse(body, *adds)
    tools = [cyl(PILOT_M3 / 2, (x, y, LID_Z0 - 12), (x, y, LID_Z0 + 0.1)) for x, y in CORNERS]
    tools += [cyl(1.0, (x, y, CAB_FLOOR_TOP), (x, y, CAB_FLOOR_TOP + PCA_STANDOFF + 0.1)) for x, y in pca_pts]
    rx = -CAB_X
    tools += [cyl(4.1, (rx - 1, JACK[0], JACK[1]), (rx + CAB_W + 1, JACK[0], JACK[1])),
              box(rx - 1, rx + CAB_W + 1, SWITCH[0] - 5, SWITCH[0] + 5, SWITCH[1] - 7.5, SWITCH[1] + 7.5),
              box(rx - 1, rx + CAB_W + 1, USB[0] - 6, USB[0] + 6, USB[1] - 4, USB[1] + 4)]
    # ventilação nas laterais
    for x in range(-6, 42, 8):
        for sy in (-1, 1):
            tools.append(box(x - 1.5, x + 1.5, *sorted((sy * (CAB_Y + 1), sy * (CAB_Y - CAB_W - 1))), -34, -16))
    # rasgos para abraçadeiras (ESP32 e XL4015) e rebaixos dos pés de borracha
    ex = ESP_X0 + ESP_L / 2
    tools += [box(ex - 2, ex + 2, y - 1.2, y + 1.2, CAB_Z0 - 1, CAB_FLOOR_TOP + 1) for y in (ESP_Y0 - 3, ESP_Y0 + ESP_W + 3)]
    xx = XL_X0 + XL_L / 2
    tools += [box(xx - 2, xx + 2, y - 1.2, y + 1.2, CAB_Z0 - 1, CAB_FLOOR_TOP + 1) for y in (XL_Y0 - 3.5, XL_Y0 + XL_W + 2)]
    tools += [cyl(5.2, (sx * 66, sy * 46, CAB_Z0 - 0.1), (sx * 66, sy * 46, CAB_Z0 + 1.0)) for sx in (-1, 1) for sy in (-1, 1)]
    return cut(body, *tools)


def make_cabinet_lid():
    lid = cq.Workplane("XY").box(2 * CAB_X, 2 * CAB_Y, LID_Z1 - LID_Z0).edges("|Z or >Z").chamfer(2.0).val() \
        .translate(cq.Vector(0, 0, (LID_Z0 + LID_Z1) / 2))
    tools = [cyl(CLEAR_M3 / 2, (x, y, LID_Z0 - 1), (x, y, LID_Z1 + 1)) for x, y in CORNERS]
    tools += [cyl(3.1, (x, y, LID_Z1 - 1.5), (x, y, LID_Z1 + 1)) for x, y in CORNERS]
    for a in (45, 135, 225, 315):
        c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
        tools.append(cyl(CLEAR_M3 / 2, (50 * c, 50 * s_, LID_Z0 - 1), (50 * c, 50 * s_, LID_Z1 + 1)))
    tools.append(cyl(8.0, (BASE_HOLE[0], BASE_HOLE[1], LID_Z0 - 1), (BASE_HOLE[0], BASE_HOLE[1], LID_Z1 + 1)))
    return cut(lid, *tools)


# ------------------------------------------------- canaletas e passa-cabos --
CAN_D, CAN_H = 6.0, 7.0               # profundidade (y) e meia-altura (z) da canaleta


def make_canaleta(x0, x1, screws):
    """Canaleta em U (grafite) presa na face externa da placa -Y do elo. Referencial do elo."""
    y0, y1 = -HALF_W - CAN_D, -HALF_W
    sh = cq.Workplane("XY").box(x1 - x0, y1 - y0, 2 * CAN_H).edges().chamfer(0.8).val() \
        .translate(cq.Vector((x0 + x1) / 2, (y0 + y1) / 2, 0))
    inner = box(x0 - 1, x1 + 1, y0 + 1.5, y1 + 0.1, -CAN_H + 1.5, CAN_H - 1.5)
    holes = [cyl(1.1, (x, y0 - 0.1, 0), (x, y0 + 1.6, 0)) for x in screws]
    heads = [cyl(2.1, (x, y0 - 0.1, 0), (x, y0 + 0.7, 0)) for x in screws]
    return cut(sh, inner, *holes, *heads)


CAN_LINK = (18.0, L2 - 17.0, (23.0, L2 - 22.0))     # x0, x1, parafusos (links 2 e 3)
CAN_WRIST = (14.5, 25.0, (20.0,))


def canaleta_pilots(screws):
    return [cyl(0.8, (x, -HALF_W - 0.1, 0), (x, -HALF_W + 3.5, 0)) for x in screws]


def cable_arch(xc, yc, z_face, down=True, w=10.0, h=4.0, length=6.0):
    """Passa-cabo em arco sobre uma face horizontal (z_face), aberto em y."""
    sgn = -1 if down else 1
    zz = sorted((z_face, z_face + sgn * (h + 1.5)))
    outer = box(xc - length / 2, xc + length / 2, yc - w / 2 - 1.5, yc + w / 2 + 1.5, *zz)
    gap = box(xc - length / 2 - 1, xc + length / 2 + 1, yc - w / 2, yc + w / 2, *sorted((z_face - sgn * 0.5, z_face + sgn * h)))
    return cut(outer, gap)


# ---------------------------------------------- placas (só visualização) ---
def make_esp32():
    pcb = box(ESP_X0, ESP_X0 + ESP_L, ESP_Y0, ESP_Y0 + ESP_W, ESP_Z, ESP_Z + 1.6)
    shield = box(ESP_X0 + ESP_L - 19, ESP_X0 + ESP_L - 1, ESP_Y0 + 1.4, ESP_Y0 + ESP_W - 1.4, ESP_Z + 1.6, ESP_Z + 4.8)
    usb = box(ESP_X0 - 1.0, ESP_X0 + 5, ESP_Y0 + ESP_W / 2 - 4, ESP_Y0 + ESP_W / 2 + 4, ESP_Z + 1.6, ESP_Z + 4.6)
    pins = [box(ESP_X0 + 6.5, ESP_X0 + 6.5 + 38.1, y - 1.27, y + 1.27, ESP_Z - 8.5, ESP_Z)
            for y in (ESP_Y0 + 1.4, ESP_Y0 + ESP_W - 1.4)]
    return fuse(pcb, shield, usb, *pins)


def make_pca9685():
    z0 = CAB_FLOOR_TOP + PCA_STANDOFF
    pcb = box(PCA_X0, PCA_X0 + PCA_L, PCA_Y0, PCA_Y0 + PCA_W, z0, z0 + 1.6)
    hdr = box(PCA_X0 + 9, PCA_X0 + PCA_L - 9, PCA_Y0 + PCA_W - 8.5, PCA_Y0 + PCA_W - 0.5, z0 + 1.6, z0 + 10.1)
    term = box(PCA_X0 + PCA_L / 2 - 5, PCA_X0 + PCA_L / 2 + 5, PCA_Y0 + 0.5, PCA_Y0 + 7.5, z0 + 1.6, z0 + 11.6)
    chip = box(PCA_X0 + 25, PCA_X0 + 35, PCA_Y0 + 9, PCA_Y0 + 15, z0 + 1.6, z0 + 2.8)
    return fuse(pcb, hdr, term, chip)


def make_xl4015():
    z0 = CAB_FLOOR_TOP + 2
    pcb = box(XL_X0, XL_X0 + XL_L, XL_Y0, XL_Y0 + XL_W, z0, z0 + 1.6)
    ind = cyl(6.5, (XL_X0 + 20, XL_Y0 + 13, z0 + 1.6), (XL_X0 + 20, XL_Y0 + 13, z0 + 9.5))
    caps = [cyl(4.0, (x, XL_Y0 + 13, z0 + 1.6), (x, XL_Y0 + 13, z0 + 12)) for x in (XL_X0 + 8, XL_X0 + 34)]
    sink = box(XL_X0 + 38, XL_X0 + 46, XL_Y0 + 5, XL_Y0 + 21, z0 + 1.6, z0 + 12)
    return fuse(pcb, ind, *caps, sink)


def make_panel_parts():
    rx = -CAB_X
    jack = fuse(cyl(5.5, (rx - 2.5, JACK[0], JACK[1]), (rx, JACK[0], JACK[1])),
                cyl(4.0, (rx, JACK[0], JACK[1]), (rx + 14, JACK[0], JACK[1])))
    jack = cut(jack, cyl(2.8, (rx - 3, JACK[0], JACK[1]), (rx + 4, JACK[0], JACK[1])))
    sw = fuse(box(rx - 2.0, rx, SWITCH[0] - 6, SWITCH[0] + 6, SWITCH[1] - 8.5, SWITCH[1] + 8.5),
              box(rx, rx + 16, SWITCH[0] - 4.8, SWITCH[0] + 4.8, SWITCH[1] - 7.3, SWITCH[1] + 7.3))
    return fuse(jack, sw)
