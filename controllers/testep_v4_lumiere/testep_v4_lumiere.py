$$$$$$$$$"""
TP1 - Véhicule de Braitenberg e-puck (Webots) : suivi de mur (Q2), vitesse (Q3), lumière (Q4)
Départ à une position aléatoire à chaque lancement.

    vitesses = BASE_SPEED + W . psValues + W_COIN . coin + g_lum . W_LUM . lsValues

Aucun if, aucun seuil dans la loi de commande (le min/max final est la limite des moteurs).

Le robot doit être déclaré « supervisor TRUE » dans le monde : c'est ce qui permet au
contrôleur de déplacer son propre robot au démarrage (position aléatoire).
"""
from controller import Supervisor
import math
import random

TIME_STEP = 32
MAX_SPEED = 6.28

robot = Supervisor()

# ------------------------------------------------------------------ position de départ aléatoire
# Positions sans obstacle (au moins 4 cm de marge), réparties dans l'arène.
DEPARTS = [(0.29, 0.16), (-0.37, -0.37), (0.17, -0.37), (-0.37, 0.17), (-0.04, 0.37),
           (-0.05, -0.03), (0.37, -0.14), (-0.10, -0.30), (-0.31, -0.10), (-0.15, 0.17),
           (0.08, 0.20)]
x, y = random.choice(DEPARTS)
cap = random.uniform(-math.pi, math.pi)
moi = robot.getSelf()
moi.getField('translation').setSFVec3f([x, y, 0.0])
moi.getField('rotation').setSFRotation([0, 0, 1, cap])
moi.resetPhysics()
print("Départ : x = %.2f  y = %.2f  cap = %.0f°" % (x, y, math.degrees(cap)))

# ------------------------------------------------------------------ capteurs et moteurs
ps = []
ls = []
for i in range(8):
    p_sensor = robot.getDevice('ps%d' % i)
    p_sensor.enable(TIME_STEP)
    ps.append(p_sensor)
    l_sensor = robot.getDevice('ls%d' % i)
    l_sensor.enable(TIME_STEP)
    ls.append(l_sensor)

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))
leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# ------------------------------------------------------------------ Q2 : suivi de mur
PS_ZERO = 67.0      # valeur des ps sans obstacle (bruit de fond)

# Colonnes :   ps0    ps1    ps2   ps3   ps4   ps5    ps6    ps7
W_BASE = [
    [         -110,  -300,   +25,    0,    0,    0,   +45,   +40],   # roue gauche
    [          +40,   +45,     0,    0,    0,  +25,  -300,  -110],   # roue droite (miroir exact)
]
ASYM = 20           # petite asymétrie : départage le cas parfaitement symétrique (axe d'un coin)
W_ASYM = [
    [        -ASYM,     0,     0,    0,    0,    0,     0, -ASYM],
    [        +ASYM,     0,     0,    0,    0,    0,     0, +ASYM],
]

# Terme « coin » : (obstacle devant) x (mur à droite - mur à gauche)
# obstacle devant + mur à droite -> tourne à gauche ; obstacle devant + mur à gauche -> tourne à droite
K_COIN = 3000
W_COIN = [-K_COIN, +K_COIN]

# ------------------------------------------------------------------ Q3 : vitesse
BASE_SPEED = 0.4 * MAX_SPEED                       # 0.4 * 6.28 rad/s = 0.05 m/s
W_SCALE = 0.3 * BASE_SPEED / (0.4 * MAX_SPEED)     # gains proportionnels à la vitesse

W = [[W_SCALE * (W_BASE[r][i] + W_ASYM[r][i]) for i in range(8)] for r in range(2)]

# ------------------------------------------------------------------ Q4 : lumière (testep_v1)
# ls e-puck : ~4095 dans le noir, la valeur BAISSE quand la lumière augmente.
# Lumière à droite (ls0, ls1, ls2) -> roue gauche accélère -> le robot tourne vers la lumière.
# Colonnes :   ls0   ls1   ls2   ls3   ls4   ls5   ls6   ls7
W_LUM = [
    [         +3.0, +2.5, +1.5, +0.5, -0.5, -1.5, -2.5, -3.0],   # roue gauche
    [         -3.0, -2.5, -1.5, -0.5, +0.5, +1.5, +2.5, +3.0],   # roue droite
]
GAIN_LUM = 3.0      # 0 = suivi de mur seul
# Inhibition de la lumière près des obstacles : g_lum = GAIN_LUM / (1 + K_INH * somme(psValues))
# Loin de tout obstacle, g_lum = GAIN_LUM ; près d'un obstacle, la lumière compte moins et
# l'évitement l'emporte (sinon la lumière plaque le robot contre la boîte qu'il longe).
K_INH = 60.0

# ------------------------------------------------------------------ boucle
while robot.step(TIME_STEP) != -1:
    psValues = [(ps[i].getValue() - PS_ZERO) / 4095.0 for i in range(8)]
    lsValues = [1.0 - ls[i].getValue() / 4095.0 for i in range(8)]
    coin = (psValues[0] + psValues[7]) * (psValues[2] - psValues[5])
    g_lum = GAIN_LUM / (1.0 + K_INH * sum(psValues))

    leftSpeed = BASE_SPEED + W_SCALE * W_COIN[0] * coin
    rightSpeed = BASE_SPEED + W_SCALE * W_COIN[1] * coin
    for i in range(8):
        leftSpeed += W[0][i] * psValues[i] + g_lum * W_LUM[0][i] * lsValues[i]
        rightSpeed += W[1][i] * psValues[i] + g_lum * W_LUM[1][i] * lsValues[i]

    leftMotor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, leftSpeed)))
    rightMotor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, rightSpeed)))
