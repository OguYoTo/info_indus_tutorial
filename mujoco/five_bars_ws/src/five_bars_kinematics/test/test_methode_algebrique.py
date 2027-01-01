"""Vérifie le modèle direct avec une seconde méthode de calcul, indépendante.

kinematics.py place A3 par intersection de deux cercles. Ici, on résout une équation
du second degré en t = tan(theta3 / 2) (portage de notre script MATLAB).
"""
import math
import unittest

from five_bars_kinematics.kinematics import Geometry, forward_kinematics

# Longueurs du schéma cinématique et décalage du stylo mesuré sur la CAO (m)
GEOMETRY = Geometry(
    l0=0.13798,     # A1A5 : entre les deux moteurs
    l1=0.080,       # A1A2 : bras gauche
    l2=0.157,       # A2A3 : avant-bras gauche (porte le stylo)
    l3=0.147,       # A3A4 : avant-bras droit
    l4=0.079,       # A4A5 : bras droit
    pen_dx=-0.016,  # stylo : 16 mm avant A3, le long de A2A3
    pen_dy=0.021,   # stylo : 21 mm sur le côté gauche de A2A3
)
TOLERANCE = 1e-9  # m : deux calculs exacts, seuls les arrondis diffèrent


def stylo_methode_algebrique(q1, q4, g):
    """Position (x, y) du stylo, ou None si le mécanisme ne peut pas se fermer."""
    # Bouts des deux bras moteurs
    a2 = (g.l1 * math.cos(q1), g.l1 * math.sin(q1))
    a4 = (g.l0 + g.l4 * math.cos(q4), g.l4 * math.sin(q4))

    # Vecteur A2 -> A4
    a = a4[0] - a2[0]
    b = a4[1] - a2[1]

    # |A2A3| = l2 donne : A*t^2 - B*t + C = 0, avec t = tan(theta3 / 2)
    k = g.l2**2 - g.l3**2 - a**2 - b**2
    A = k + 2 * a * g.l3
    B = 4 * g.l3 * b
    C = k - 2 * a * g.l3
    discriminant = B**2 - 4 * A * C
    if discriminant < 0:
        return None

    # theta3 : direction de A4 vers A3. Racine "+" : assemblage du vrai robot
    theta3 = 2 * math.atan2(B + math.sqrt(discriminant), 2 * A)
    a3 = (a4[0] + g.l3 * math.cos(theta3), a4[1] + g.l3 * math.sin(theta3))

    # Décalage du stylo : theta2 est la direction de A2 vers A3
    theta2 = math.atan2(a3[1] - a2[1], a3[0] - a2[0])
    return (a3[0] + g.pen_dx * math.cos(theta2) - g.pen_dy * math.sin(theta2),
            a3[1] + g.pen_dx * math.sin(theta2) + g.pen_dy * math.cos(theta2))


class TestMethodeAlgebrique(unittest.TestCase):

    def test_meme_position_du_stylo(self):
        """Les deux méthodes concordent sur tout le débattement des moteurs."""
        for q1_deg in range(30, 171, 10):
            for q4_deg in range(10, 151, 10):
                with self.subTest(q1_deg=q1_deg, q4_deg=q4_deg):
                    q1, q4 = math.radians(q1_deg), math.radians(q4_deg)
                    attendu = stylo_methode_algebrique(q1, q4, GEOMETRY)
                    obtenu = forward_kinematics(q1, q4, GEOMETRY)
                    if attendu is None:
                        self.assertIsNone(obtenu)
                    else:
                        self.assertIsNotNone(obtenu)
                        self.assertLess(math.dist(attendu, obtenu), TOLERANCE)

    def test_configuration_impossible(self):
        """Bras croisés : les deux méthodes signalent que rien ne se ferme."""
        q1, q4 = math.radians(30), math.radians(150)
        self.assertIsNone(stylo_methode_algebrique(q1, q4, GEOMETRY))
        self.assertIsNone(forward_kinematics(q1, q4, GEOMETRY))


if __name__ == '__main__':
    unittest.main()