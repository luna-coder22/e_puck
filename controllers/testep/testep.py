"""
TP1 - Véhicule de Braitenberg e-puck (Webots) - suivi de mur (Q2) et vitesse (Q3)
À partir de testep_v2.

    vitesses = BASE_SPEED + W . psValues

Aucun if, aucun seuil (le min/max final est la limite physique des moteurs).

Corrections par rapport à testep_v2 :
  1. psValues = (ps - PS_ZERO) / 4095 : on retire la valeur lue sans obstacle (~67).
  2. ps1/ps6 (diagonales) repoussent plus fort que ps2/ps5 (côtés) n'attirent :
     le robot a une distance d'équilibre au mur au lieu de le frotter.
  3. Terme « coin » : coin = (ps0 + ps7) x (ps2 - ps5)
     (obstacle devant) x (mur à droite - mur à gauche). Dans un coin concave, le robot
     tourne du côté opposé au mur qu'il suit : à gauche si le mur est à droite, à droite
     si le mur est à gauche. Il garde donc son sens de suivi, sans demi-tour.
  4. Petite asymétrie ASYM = 20 (v3 : 60) : elle ne sert que dans le cas parfaitement
     symétrique (robot dans l'axe d'un coin, coin = 0), où sinon seul le bruit des
     capteurs permet de choisir un côté. Ailleurs le terme coin domine.
"""
from controller import Robot

TIME_STEP = 32
MAX_SPEED = 6.28

robot = Robot()

ps = []
for i in range(8):
    sensor = robot.getDevice('ps%d' % i)
    sensor.enable(TIME_STEP)
    ps.append(sensor)

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))
leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

PS_ZERO = 67.0      # valeur des ps sans obstacle (bruit de fond)

# Colonnes :   ps0    ps1    ps2   ps3   ps4   ps5    ps6    ps7
W_BASE = [
    [         -110,  -300,   +25,    0,    0,    0,   +45,   +40],   # roue gauche
    [          +40,   +45,     0,    0,    0,  +25,  -300,  -110],   # roue droite (miroir exact)
]
ASYM = 20           # petite asymétrie : départage le cas parfaitement symétrique
W_ASYM = [
    [        -ASYM,     0,     0,    0,    0,    0,     0, -ASYM],
    [        +ASYM,     0,     0,    0,    0,    0,     0, +ASYM],
]

# Q3 : vitesse de base et gain proportionnel à la vitesse
BASE_SPEED = 0.4 * MAX_SPEED                       # 0.4 * 6.28 rad/s = 0.05 m/s
W_SCALE = 0.3 * BASE_SPEED / (0.4 * MAX_SPEED)     # si la vitesse double, les gains doublent

W = [[W_SCALE * (W_BASE[r][i] + W_ASYM[r][i]) for i in range(8)] for r in range(2)]

# Terme « coin » : (obstacle devant) x (mur à droite - mur à gauche)
# coin > 0 : obstacle devant ET mur à droite -> tourner à gauche (roue droite +, roue gauche -)
# coin < 0 : obstacle devant ET mur à gauche -> tourner à droite
K_COIN = 3000
W_COIN = [-K_COIN, +K_COIN]
print("W =", [[round(w, 1) for w in row] for row in W])

while robot.step(TIME_STEP) != -1:
    psValues = [(ps[i].getValue() - PS_ZERO) / 4095.0 for i in range(8)]

    leftSpeed = BASE_SPEED
    rightSpeed = BASE_SPEED
    for i in range(8):
        leftSpeed += W[0][i] * psValues[i]
        rightSpeed += W[1][i] * psValues[i]

    coin = (psValues[0] + psValues[7]) * (psValues[2] - psValues[5])
    leftSpeed += W_SCALE * W_COIN[0] * coin
    rightSpeed += W_SCALE * W_COIN[1] * coin

    leftMotor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, leftSpeed)))
    rightMotor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, rightSpeed)))