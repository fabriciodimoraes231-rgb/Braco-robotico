"""
Parâmetros do braço robótico 5 eixos + garra (servos SG90).

Todas as medidas em milímetros. Antes de imprimir, MEÇA seus servos e horns
com paquímetro e ajuste a seção SG90 / HORN: há variação entre fabricantes
de SG90 de até ~0,5 mm.

Convenção de eixos do servo ("coordenadas do servo"):
  x = comprimento do corpo (o eixo de saída fica deslocado para +x)
  y = largura do corpo
  z = altura (z = 0 no fundo do servo, eixo de saída aponta para +z)
"""

# ---------------------------------------------------------------- SG90 ----
BODY_L = 22.8        # comprimento do corpo (sem as abas)
BODY_W = 12.2        # largura do corpo
BODY_H = 22.7        # altura do corpo (fundo até o topo da caixa)
TAB_L = 32.4         # comprimento total incluindo as abas de fixação
TAB_T = 2.5          # espessura das abas
TAB_Z = 15.9         # altura da face de baixo das abas, medida do fundo
TAB_HOLE_SPACING = 27.6   # distância entre os furos das abas
SHAFT_X = 5.4        # deslocamento do eixo de saída em relação ao centro do corpo
BOSS_D = 11.8        # diâmetro do ressalto da engrenagem no topo
BOSS_TOP = 26.7      # altura do topo do ressalto
SPLINE_D = 4.8       # diâmetro do estriado do eixo
SPLINE_TOP = 29.9    # altura do topo do estriado

# ---------------------------------------------------- horn de 1 braço ----
HORN_Z0 = 30.0       # altura da face de baixo da placa do horn (montado)
HORN_T = 1.5         # espessura da placa do horn
HORN_HUB_D = 7.0     # diâmetro do cubo do horn
HORN_ARM_LEN = 17.5  # centro do eixo até a ponta do braço do horn
HORN_W_HUB = 7.4     # largura do braço junto ao cubo (com folga)
HORN_W_TIP = 4.4     # largura do braço na ponta (com folga)
HORN_HOLE_R = (10.0, 14.0)  # raios dos furos-guia para os parafusos do horn

# ------------------------------------------------------- impressão/folgas --
CLR = 0.3            # folga entre o corpo do servo e o berço
PILOT_M2 = 1.6       # furo-guia para parafuso auto-atarraxante M2 (parafusos do SG90)
PILOT_M3 = 2.5       # furo-guia para parafuso M3 auto-atarraxante em plástico
CLEAR_M3 = 3.4       # furo passante M3
ACCESS_D = 5.8       # furo de acesso ao parafuso central do horn

# ------------------------------------------------------------- berço ------
WALL = 2.0           # parede lateral do berço
FLOOR = 2.5          # fundo do berço
CRADLE_X = TAB_L / 2 + 1.0              # meia-extensão do berço em x (servo)
CRADLE_Y = BODY_W / 2 + CLR + WALL      # meia-extensão do berço em y (servo)
BOSS_PIVOT_D = 9.0   # ressalto do pivô (lado oposto ao horn) embaixo do berço
BOSS_PIVOT_H = 2.5
PIVOT_GAP = 0.5      # folga axial entre o ressalto e a placa do elo

# --------------------------------------------------------------- elos -----
PLATE_T = 4.0        # espessura das placas laterais dos elos
PLATE_R = 10.0       # raio da ponta arredondada na junta
LINK_H = 2 * CRADLE_Y  # altura das placas (no plano do braço)

L2 = 60.0            # ombro -> cotovelo
L3 = 60.0            # cotovelo -> punho (pitch)

# ---------------------------------------------------------- base/giro -----
BASE_R = 45.0        # raio externo da base
BASE_WALL = 3.0
BASE_RING_R_IN = 28.0  # abertura central do anel de apoio
TT_R = 44.0          # raio do prato giratório
TT_T = 4.0           # espessura do prato giratório
TT_GAP = 0.3         # folga entre o anel da base e o prato
SHOULDER_X = -14.0   # recuo do ombro em x (deixa livre o acesso ao parafuso do horn da base)

# --------------------------------------------------------------- garra ----
GEAR_M = 1.5         # módulo das engrenagens
GEAR_Z = 14          # número de dentes (as duas iguais, 1:1)
GEAR_T = 6.0         # espessura das engrenagens e dedos
GEAR_BACKLASH = 0.15
FINGER_W = 6.0
FINGER_LEN = 46.0    # do centro da engrenagem até a ponta do dedo
FINGER_GAP = 0.5     # meia folga entre os dedos fechados

# ---- derivados (não editar) ----------------------------------------------
# Plano médio do braço em coordenadas z do servo (as juntas de pitch ficam
# simétricas em y = 0 do elo).
PIVOT_PLATE_OUT = -(FLOOR + BOSS_PIVOT_H + PIVOT_GAP + PLATE_T)  # -9.5
HORN_PLATE_OUT = HORN_Z0 + PLATE_T                               # 34.0
Z_MID = (PIVOT_PLATE_OUT + HORN_PLATE_OUT) / 2                    # 12.25
HALF_W = (HORN_PLATE_OUT - PIVOT_PLATE_OUT) / 2                   # 21.75
Y_IN = HALF_W - PLATE_T                                           # 17.75
