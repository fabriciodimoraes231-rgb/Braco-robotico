"""
Geometria paramétrica do braço robótico (CadQuery).

Cada função make_* devolve um cq.Shape no referencial local da peça.
assemble(q) devolve a montagem completa numa pose (ângulos em graus).
"""
import math
import numpy as np
import cadquery as cq

from params import *  # noqa: F401,F403

V = cq.Vector


# ------------------------------------------------------------- helpers ----
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(r, p0, p1):
    p0, p1 = V(*p0), V(*p1)
    d = p1 - p0
    return cq.Solid.makeCylinder(r, d.Length, p0, d.normalized())


def fuse(*shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


def cut(shape, *tools):
    for t in tools:
        shape = shape.cut(t)
    return shape.clean()


def Rx(a):
    a = math.radians(a); c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def Ry(a):
    a = math.radians(a); c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def Rz(a):
    a = math.radians(a); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def T(x=0, y=0, z=0):
    m = np.eye(4); m[:3, 3] = [x, y, z]
    return m


def M(*mats):
    out = np.eye(4)
    for m in mats:
        out = out @ m
    return out


def apply(shape, mat):
    from OCP.gp import gp_Trsf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    t = gp_Trsf()
    m = [float(v) for v in np.asarray(mat)[:3].ravel()]
    t.SetValues(*m)
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def prism_xy(pts, z0, z1):
    """Polígono no plano XY extrudado de z0 a z1."""
    wp = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
    return wp.val()


# --------------------------------------------- transformações dos servos ----
# Servo de PITCH dentro de um elo: o elo aponta para +X, o eixo da junta é Y.
# x_servo -> +X, z_servo -> +Y, y_servo -> -Z. O eixo de saída fica sobre o
# ponto da junta e o plano médio do braço (y = 0) fica em z_servo = Z_MID.
def servo_pitch_frame(jx=0.0):
    return M(T(jx - SHAFT_X, -Z_MID, 0), Rx(-90))


# Servo de ROLL no punho: z_servo -> +X (eixo do punho), x_servo -> +Z.
def servo_roll_frame(x0):
    R = np.array([[0, 0, 1, 0], [0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    return M(T(x0, 0, -SHAFT_X), R)


# Servo da garra: z_servo -> +Z, x_servo -> -Y (rotação de -90° em Z).
def servo_grip_frame(xg, yg, zb):
    return M(T(xg, yg + SHAFT_X, zb), Rz(-90))


# Servo da base: em pé, eixo de saída na origem.
def servo_base_frame():
    return T(-SHAFT_X, 0, 0)


# -------------------------------------------------------------- servo -----
def make_sg90():
    body = box(-BODY_L / 2, BODY_L / 2, -BODY_W / 2, BODY_W / 2, 0, BODY_H)
    tabs = box(-TAB_L / 2, TAB_L / 2, -BODY_W / 2, BODY_W / 2, TAB_Z, TAB_Z + TAB_T)
    boss = cyl(BOSS_D / 2, (SHAFT_X, 0, BODY_H - 0.1), (SHAFT_X, 0, BOSS_TOP))
    spline = cyl(SPLINE_D / 2, (SHAFT_X, 0, BOSS_TOP - 0.1), (SHAFT_X, 0, SPLINE_TOP))
    holes = [cyl(1.0, (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z - 1), (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z + 4))
             for sx in (-1, 1)]
    return cut(fuse(body, tabs, boss, spline), *holes)


# ---------------------------------------------------------------- horn ----
def horn_outline_solid(z0, z1, grow=0.0):
    """Contorno do horn de 1 braço no plano XY (braço para +X), de z0 a z1."""
    hub = cyl(HORN_HUB_D / 2 + 0.25 + grow, (0, 0, z0), (0, 0, z1))
    w0, w1 = HORN_W_HUB / 2 + grow, HORN_W_TIP / 2 + grow
    arm = prism_xy([(0, -w0), (HORN_ARM_LEN, -w1), (HORN_ARM_LEN, w1), (0, w0)], z0, z1)
    tip = cyl(w1, (HORN_ARM_LEN, 0, z0), (HORN_ARM_LEN, 0, z1))
    return fuse(hub, arm, tip)


def horn_pocket(depth=HORN_T + 0.1):
    """Ferramenta de corte (local: braço em +X, profundidade em +Z a partir de z=0)."""
    pocket = horn_outline_solid(-0.01, depth)
    access = cyl(ACCESS_D / 2, (0, 0, -1), (0, 0, 20))
    holes = [cyl(0.75, (r, 0, -1), (r, 0, 20)) for r in HORN_HOLE_R]
    return fuse(pocket, access, *holes)


def make_horn_visual():
    """Horn montado, só para visualização (local: igual a horn_pocket)."""
    plate = horn_outline_solid(0, HORN_T, grow=-0.3)
    hub = cyl(HORN_HUB_D / 2, (0, 0, -(HORN_Z0 - 27.0)), (0, 0, 0.01))
    return fuse(plate, hub)


# --------------------------------------------------------------- berço ----
def make_cradle(boss=False, slots=("front_wall", "back_floor")):
    """Berço do SG90 em coordenadas do servo."""
    outer = box(-CRADLE_X, CRADLE_X, -CRADLE_Y, CRADLE_Y, -FLOOR, TAB_Z)
    pocket = box(-BODY_L / 2 - CLR, BODY_L / 2 + CLR, -BODY_W / 2 - CLR, BODY_W / 2 + CLR, 0, TAB_Z + 1)
    holes = [cyl(PILOT_M2 / 2, (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z - 8), (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z + 1))
             for sx in (-1, 1)]
    tools = [pocket, *holes]
    pin = BODY_L / 2 + CLR
    if "front_wall" in slots:
        tools.append(box(pin - 0.2, CRADLE_X + 0.1, -2.5, 2.5, 0, 6))
    if "back_wall" in slots:
        tools.append(box(-CRADLE_X - 0.1, -pin + 0.2, -2.5, 2.5, 0, 6))
    if "back_floor" in slots:
        tools.append(box(-pin, -pin + 4, -2.5, 2.5, -FLOOR - 0.1, 0.1))
    shape = outer
    if boss:
        b = cyl(BOSS_PIVOT_D / 2, (SHAFT_X, 0, -FLOOR - BOSS_PIVOT_H), (SHAFT_X, 0, -FLOOR + 0.01))
        shape = fuse(shape, b)
        tools.append(cyl(PILOT_M3 / 2, (SHAFT_X, 0, -FLOOR - BOSS_PIVOT_H - 0.1), (SHAFT_X, 0, -0.4)))
    return cut(shape, *tools)


# --------------------------------------------------------------- elos -----
CR_BACK = -CRADLE_X - SHAFT_X     # traseira do berço relativa ao eixo (-22.6)
CR_FRONT = CRADLE_X - SHAFT_X     # frente do berço relativa ao eixo (11.8)
HZ = LINK_H / 2


def _plate(y0, y1, x_end):
    return fuse(cyl(PLATE_R, (0, y0, 0), (0, y1, 0)), box(0, x_end, y0, y1, -HZ, HZ))


def _bridge_holes(xm, y_top, depth=10):
    return [cyl(PILOT_M3 / 2, (xm, y_top + 0.1, zz), (xm, y_top - depth, zz)) for zz in (-4.5, 4.5)]


def make_link_A(L):
    """Elo de pitch, lado do pivô: placa -Y + ponte + berço do próximo servo."""
    xb0, xb1 = L - 30.0, L + CR_BACK
    plate = _plate(-HALF_W, -Y_IN, L - 12.0)
    # enchimento entre a placa -Y e o fundo do berço (0,5 mm de sobreposição)
    fill = box(L + CR_BACK, L - 12.0, -Y_IN - 0.01, (-FLOOR - Z_MID) + 0.5, -HZ, HZ)
    bridge = box(xb0, xb1, -HALF_W, Y_IN, -HZ, HZ)
    cradle = apply(make_cradle(boss=True, slots=("front_wall", "back_floor")), servo_pitch_frame(L))
    glue = box(L + CR_BACK - 0.4, L + CR_BACK + 0.6, -FLOOR - Z_MID, TAB_Z - Z_MID, -HZ, HZ)
    body = fuse(plate, fill, bridge, cradle, glue)
    # recorta de novo o bolsão do servo (o 'glue' não pode invadir)
    pocket = apply(box(-BODY_L / 2 - CLR, BODY_L / 2 + CLR, -BODY_W / 2 - CLR, BODY_W / 2 + CLR, 0, 40),
                   servo_pitch_frame(L))
    pin = BODY_L / 2 + CLR
    cable = apply(box(-pin, -pin + 4, -2.5, 2.5, -20, 0.1), servo_pitch_frame(L))
    pivot = cyl(CLEAR_M3 / 2, (0, -HALF_W - 1, 0), (0, -Y_IN + 1, 0))
    return cut(body, pocket, cable, pivot, *_bridge_holes((xb0 + xb1) / 2, Y_IN))


def make_link_B(x_end, xm):
    """Placa do lado do horn (peça separada, parafusada na ponte)."""
    plate = _plate(Y_IN, HALF_W, x_end)
    # bolsão do horn na face interna (y = Y_IN), braço do horn para +X
    pocket = apply(horn_pocket(), M(T(0, Y_IN, 0), Rx(-90)))
    screws = [cyl(CLEAR_M3 / 2, (xm, Y_IN - 1, zz), (xm, HALF_W + 1, zz)) for zz in (-4.5, 4.5)]
    return cut(plate, pocket, *screws)


def link_B_params(L):
    xb0, xb1 = L - 30.0, L + CR_BACK
    return xb1, (xb0 + xb1) / 2


# ----------------------------------------------------------------- punho --
WR_XB0, WR_XB1 = 18.0, 25.6
WR_X0 = WR_XB1 + FLOOR - 0.6          # fundo do servo de roll (27.5)
GRIP_X0 = WR_X0 + HORN_Z0             # face interna da base da garra (57.5)


def make_wrist_A():
    plate = _plate(-HALF_W, -Y_IN, WR_XB1)
    bridge = box(WR_XB0, WR_XB1, -HALF_W, Y_IN, -HZ, HZ)
    cradle = apply(make_cradle(boss=False, slots=("front_wall", "back_wall")), servo_roll_frame(WR_X0))
    body = fuse(plate, bridge, cradle)
    pivot = cyl(CLEAR_M3 / 2, (0, -HALF_W - 1, 0), (0, -Y_IN + 1, 0))
    return cut(body, pivot, *_bridge_holes((WR_XB0 + WR_XB1) / 2, Y_IN))


def make_wrist_B():
    return make_link_B(WR_XB1, (WR_XB0 + WR_XB1) / 2)


# ------------------------------------------------------------ base/giro ---
TT_Z0 = HORN_Z0                     # face de baixo do prato (servo da base com fundo em z=0)
TT_Z1 = TT_Z0 + TT_T
RING_TOP = TT_Z0 - TT_GAP
Z_J2 = TT_Z1 - CR_BACK - 0.6        # altura do eixo do ombro (56.0)


def make_base():
    floor = cyl(BASE_R, (0, 0, -FLOOR), (0, 0, 0))
    wall = cut(cyl(BASE_R, (0, 0, -FLOOR), (0, 0, RING_TOP)),
               cyl(BASE_R - BASE_WALL, (0, 0, -5), (0, 0, RING_TOP + 1)))
    ring = cut(cyl(BASE_R, (0, 0, RING_TOP - 3), (0, 0, RING_TOP)),
               cyl(BASE_RING_R_IN, (0, 0, RING_TOP - 4), (0, 0, RING_TOP + 1)))
    ears = []
    for a in (45, 135, 225, 315):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        ears.append(cyl(7, (49 * c, 49 * s, -FLOOR), (49 * c, 49 * s, 1.5)))
    cradle = apply(make_cradle(boss=False, slots=("front_wall", "back_wall")), servo_base_frame())
    body = fuse(floor, wall, ring, cradle, *ears)
    tools = [apply(box(-BODY_L / 2 - CLR, BODY_L / 2 + CLR, -BODY_W / 2 - CLR, BODY_W / 2 + CLR, 0, 40),
                   servo_base_frame()),
             box(-BASE_R - 1, -BASE_R + BASE_WALL + 1, -6, 6, 0, 10)]  # janela dos cabos
    for a in (45, 135, 225, 315):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        tools.append(cyl(CLEAR_M3 / 2, (50 * c, 50 * s, -5), (50 * c, 50 * s, 5)))
    return cut(body, *tools)


SHOULDER_FRAME = M(T(SHOULDER_X, 0, Z_J2), Ry(-90))   # elo virtual "aponta para cima"


def make_turntable():
    disc = cyl(TT_R, (0, 0, TT_Z0), (0, 0, TT_Z1))
    cradle = apply(make_cradle(boss=True, slots=("front_wall", "back_floor")),
                   M(SHOULDER_FRAME, servo_pitch_frame(0)))
    body = fuse(disc, cradle)
    pocket = apply(horn_pocket(), T(0, 0, TT_Z0))
    return cut(body, pocket)


# ---------------------------------------------------------------- garra ---
GX_G = GRIP_X0 + 4 + 14.0           # centro das engrenagens em x (75.5)
GY = GEAR_M * GEAR_Z / 2            # meio entre-eixos (10.5)
GZ_B = -(HORN_Z0 + GEAR_T / 2)      # fundo do servo da garra (-33)
DECK_Z0 = GZ_B + TAB_Z + TAB_T      # face de baixo do deck (-14.6)
DECK_Z1 = DECK_Z0 + 3.0
GEAR_Z0, GEAR_Z1 = -GEAR_T / 2, GEAR_T / 2
G_Y0, G_Y1 = -20.0, 34.5            # extensão em y da base da garra


def gear_points(z=GEAR_Z, m=GEAR_M, alpha=20.0, backlash=GEAR_BACKLASH, n=10):
    a = math.radians(alpha)
    rp = m * z / 2; rb = rp * math.cos(a); ra = rp + m; rf = rp - 1.25 * m
    inv = lambda t: math.tan(t) - t
    psi_p = math.pi / (2 * z) - backlash / (2 * rp)
    r0 = max(rb, rf)
    rs = [r0 + (ra - r0) * i / (n - 1) for i in range(n)]
    psis = [psi_p + inv(a) - inv(math.acos(min(1.0, rb / r))) for r in rs]
    pts = []
    for i in range(z):
        th = 2 * math.pi * i / z
        gap = th - math.pi / z
        pts.append((rf * math.cos(gap), rf * math.sin(gap)))
        pts.append((rf * math.cos(th - psis[0]), rf * math.sin(th - psis[0])))
        for r, p in zip(rs, psis):
            pts.append((r * math.cos(th - p), r * math.sin(th - p)))
        for r, p in reversed(list(zip(rs, psis))):
            pts.append((r * math.cos(th + p), r * math.sin(th + p)))
        pts.append((rf * math.cos(th + psis[0]), rf * math.sin(th + psis[0])))
    return pts


def _finger(sign):
    """Dedo no referencial do centro da engrenagem. sign=+1 engrenagem de cima (y>0)."""
    w = FINGER_W / 2
    ex, ey = 26.0, -6.5 * sign
    L = math.hypot(ex, ey); nx, ny = -ey / L * w, ex / L * w
    bar = prism_xy([(nx, ny), (ex + nx, ey + ny), (ex - nx, ey - ny), (-nx, -ny)], GEAR_Z0, GEAR_Z1)
    inner = -(GY - FINGER_GAP) * sign
    y0, y1 = sorted((inner, inner + FINGER_W * sign))
    pad = box(24.0, FINGER_LEN, y0, y1, GEAR_Z0, GEAR_Z1)
    return fuse(bar, pad)


def make_gear_A():
    """Engrenagem motora (no horn do servo da garra) + dedo. Local: centro na origem."""
    g = prism_xy(gear_points(), GEAR_Z0, GEAR_Z1)
    body = fuse(g, _finger(+1))
    pocket = apply(horn_pocket(), T(0, 0, GEAR_Z0))
    return cut(body, pocket)


def make_gear_B():
    """Engrenagem movida (gira num parafuso M3) + dedo espelhado. Local: centro na origem."""
    g = apply(prism_xy(gear_points(), GEAR_Z0, GEAR_Z1), Rz(180.0 / GEAR_Z))
    body = fuse(g, _finger(-1))
    return cut(body, cyl(CLEAR_M3 / 2, (0, 0, -10), (0, 0, 10)))


SERVO_GRIP_FRAME = servo_grip_frame(GX_G, GY, GZ_B)


def make_gripper_base():
    plate = box(GRIP_X0, GRIP_X0 + 4, G_Y0, G_Y1, DECK_Z0, 9.0)
    deck = box(GRIP_X0, GX_G + 14, G_Y0, G_Y1, DECK_Z0, DECK_Z1)
    pin = cyl(4.0, (GX_G, -GY, DECK_Z1 - 0.5), (GX_G, -GY, GEAR_Z0 - 0.3))
    gusset = prism_xy([(0, 0), (8, 0), (0, 8)], 0, 3)   # reforço entre placa e deck
    gussets = [apply(gusset, M(T(GRIP_X0 + 4, yy, DECK_Z1), Rx(90))) for yy in (G_Y0 + 3, G_Y1)]
    body = fuse(plate, deck, pin, *gussets)
    # bolsão do horn do servo de roll: face interna x = GRIP_X0, braço para +Y
    pocket = apply(horn_pocket(), M(T(GRIP_X0, 0, 0), Rx(90), Ry(90)))
    servo_cut = apply(box(-BODY_L / 2 - CLR, BODY_L / 2 + CLR, -BODY_W / 2 - CLR, BODY_W / 2 + CLR, 10, 40),
                      SERVO_GRIP_FRAME)
    tab_holes = [apply(cyl(PILOT_M2 / 2, (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z), (sx * TAB_HOLE_SPACING / 2, 0, TAB_Z + 8)),
                       SERVO_GRIP_FRAME) for sx in (-1, 1)]
    pin_hole = cyl(PILOT_M3 / 2, (GX_G, -GY, DECK_Z1 + 0.5), (GX_G, -GY, GEAR_Z0))
    return cut(body, pocket, servo_cut, pin_hole, *tab_holes)


# ------------------------------------------------------------- montagem ---
PARTS = {}


def parts():
    if not PARTS:
        xb1, xm = link_B_params(L2)
        xb1_3, xm_3 = link_B_params(L3)
        PARTS.update(
            base=make_base(),
            turntable=make_turntable(),
            link2_A=make_link_A(L2),
            link2_B=make_link_B(xb1, xm),
            link3_A=make_link_A(L3),
            link3_B=make_link_B(xb1_3, xm_3),
            wrist_A=make_wrist_A(),
            wrist_B=make_wrist_B(),
            gripper_base=make_gripper_base(),
            gear_A=make_gear_A(),
            gear_B=make_gear_B(),
            sg90=make_sg90(),
            horn=make_horn_visual(),
        )
    return PARTS


def frames(q):
    """Referenciais de cada corpo. q = [base, ombro, cotovelo, punho_pitch, punho_roll, garra] em graus."""
    q1, q2, q3, q4, q5, g = q
    F = {}
    F["base"] = np.eye(4)
    F["T1"] = Rz(q1)
    F["L2"] = M(F["T1"], T(SHOULDER_X, 0, Z_J2), Ry(-90 + q2))
    F["L3"] = M(F["L2"], T(L2, 0, 0), Ry(q3))
    F["L4"] = M(F["L3"], T(L3, 0, 0), Ry(q4))
    F["G"] = M(F["L4"], Rx(q5))
    F["gA"] = M(F["G"], T(GX_G, GY, 0), Rz(g))
    F["gB"] = M(F["G"], T(GX_G, -GY, 0), Rz(-g))
    return F


def assemble(q, with_horns=True):
    """Lista de (nome, shape, tipo) na pose q. tipo: 'print', 'servo' ou 'horn'."""
    P = parts(); F = frames(q)
    out = [
        ("base", apply(P["base"], F["base"]), "print"),
        ("turntable", apply(P["turntable"], F["T1"]), "print"),
        ("link2_A", apply(P["link2_A"], F["L2"]), "print"),
        ("link2_B", apply(P["link2_B"], F["L2"]), "print"),
        ("link3_A", apply(P["link3_A"], F["L3"]), "print"),
        ("link3_B", apply(P["link3_B"], F["L3"]), "print"),
        ("wrist_A", apply(P["wrist_A"], F["L4"]), "print"),
        ("wrist_B", apply(P["wrist_B"], F["L4"]), "print"),
        ("gripper_base", apply(P["gripper_base"], F["G"]), "print"),
        ("gear_A", apply(P["gear_A"], F["gA"]), "print"),
        ("gear_B", apply(P["gear_B"], F["gB"]), "print"),
        ("servo1", apply(P["sg90"], M(F["base"], servo_base_frame())), "servo"),
        ("servo2", apply(P["sg90"], M(F["T1"], SHOULDER_FRAME, servo_pitch_frame(0))), "servo"),
        ("servo3", apply(P["sg90"], M(F["L2"], servo_pitch_frame(L2))), "servo"),
        ("servo4", apply(P["sg90"], M(F["L3"], servo_pitch_frame(L3))), "servo"),
        ("servo5", apply(P["sg90"], M(F["L4"], servo_roll_frame(WR_X0))), "servo"),
        ("servo6", apply(P["sg90"], M(F["G"], SERVO_GRIP_FRAME)), "servo"),
    ]
    if with_horns:
        h = P["horn"]
        out += [
            ("horn1", apply(h, M(F["T1"], T(0, 0, HORN_Z0))), "horn"),
            ("horn2", apply(h, M(F["L2"], T(0, Y_IN, 0), Rx(-90))), "horn"),
            ("horn3", apply(h, M(F["L3"], T(0, Y_IN, 0), Rx(-90))), "horn"),
            ("horn4", apply(h, M(F["L4"], T(0, Y_IN, 0), Rx(-90))), "horn"),
            ("horn5", apply(h, M(F["G"], T(GRIP_X0, 0, 0), Rx(90), Ry(90))), "horn"),
            ("horn6", apply(h, M(F["gA"], T(0, 0, GEAR_Z0))), "horn"),
        ]
    return out
