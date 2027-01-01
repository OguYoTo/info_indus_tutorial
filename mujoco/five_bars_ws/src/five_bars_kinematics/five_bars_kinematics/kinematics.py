"""Modèles géométriques DIRECT et INVERSE du système 5 barres — À IMPLÉMENTER.

Les tests test/test_kinematics.py comparent ces fonctions à la simulation MuJoCo
(headless). Ils ÉCHOUENT tant que les fonctions ne sont pas implémentées.

Conventions (schéma cinématique du cours, repère R0) :
  * A1 = (0, 0) : axe du moteur gauche ; A5 = (l0, 0) : axe du moteur droit ;
  * q1 : angle ABSOLU (par rapport à x0) du bras gauche A1A2  (|A1A2| = l1) ;
  * q4 : angle ABSOLU (par rapport à x0) du bras droit  A5A4  (|A5A4| = l4) ;
  * avant-bras gauche A2A3 (l2), avant-bras droit A4A3 (l3), fermés en A3 ;
  * le stylo est fixé sur l'avant-bras gauche (link2), DÉCALÉ par rapport à A3 :
        P = A3 + pen_dx * u2 + pen_dy * v2
    avec u2 = (A3 - A2) / l2 et v2 = u2 tourné de +90° (vers la gauche de A2->A3).
  * toutes les longueurs en mètres, les angles en radians.

Mode d'assemblage attendu (celui du robot, du schéma et de la simulation) :
  * modèle direct : A3 est à GAUCHE du vecteur A2->A4 (le coude A3 "vers le haut",
    loin du bâti) ;
  * modèle inverse : A2 est à GAUCHE du vecteur A1->P (bras gauche "coude à gauche")
    et A4 est à DROITE du vecteur A5->A3 (bras droit "coude à droite").
"""
from __future__ import annotations
import math

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class Geometry:
    """Paramètres géométriques (m). Voir five_bars_description/config/geometry.yaml."""

    l0: float
    l1: float
    l2: float
    l3: float
    l4: float
    pen_dx: float
    pen_dy: float



def circle_intersection(c1, r1, c2, r2, left):
    """Intersection de deux cercles, à gauche (ou à droite) du vecteur c1 -> c2."""
    dx, dy = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(dx, dy)
    # Cas où les cercles ne se coupent pas
    # Si la distance entre les centres est nulle ou trop grande/petite, pas d'intersection
    if d == 0 or d > r1 + r2 or d < abs(r1 - r2):
        return None
    ex, ey = dx / d, dy / d
    a = (r1**2 - r2**2 + d**2) / (2 * d)
    h = math.sqrt(max(r1**2 - a**2, 0.0))
    s = 1.0 if left else -1.0
    return (c1[0] + a * ex - s * h * ey,
            c1[1] + a * ey + s * h * ex)


def forward_kinematics(q1: float, q4: float, geometry: Geometry) -> Optional[Tuple[float, float]]:
    """Modèle géométrique direct.

    :param q1: angle absolu du bras gauche (rad)
    :param q4: angle absolu du bras droit (rad)
    :param geometry: paramètres géométriques
    :return: (x, y) de la pointe du stylo dans R0 (m), ou None si la chaîne ne
             peut pas se fermer pour ces angles (|A2A4| > l2 + l3 ou < |l2 - l3|).
    """
    g = geometry
    # 1. Bouts des deux bras moteurs
    a2 = (g.l1 * math.cos(q1), g.l1 * math.sin(q1))
    a4 = (g.l0 + g.l4 * math.cos(q4), g.l4 * math.sin(q4))
    # 2. A3 : croisement des deux cercles
    a3 = circle_intersection(a2, g.l2, a4, g.l3, left=True)
    if a3 is None:
        return None
    # 3. Le stylo, décalé par rapport à A3
    ux, uy = (a3[0] - a2[0]) / g.l2, (a3[1] - a2[1]) / g.l2
    return (a3[0] + g.pen_dx * ux - g.pen_dy * uy,
            a3[1] + g.pen_dx * uy + g.pen_dy * ux)


def inverse_kinematics(x: float, y: float, geometry: Geometry) -> Optional[Tuple[float, float]]:
    """Modèle géométrique inverse.

    :param x: abscisse de la pointe du stylo dans R0 (m)
    :param y: ordonnée de la pointe du stylo dans R0 (m)
    :param geometry: paramètres géométriques
    :return: (q1, q4) en rad, dans ]-pi, pi], ou None si le point n'est pas atteignable.

    Indice : le stylo étant rigidement lié à link2, la chaîne A1 -> A2 -> P est un
    bras plan à 2 segments de longueurs l1 et |A2P|. Une fois A2 trouvé, on en déduit
    A3, puis A4 (et q4) par la chaîne droite A5 -> A4 -> A3.
    """
    g = geometry
    # 1. Le stylo vu depuis A2 : distance lp et angle beta (constants)
    lp = math.hypot(g.l2 + g.pen_dx, g.pen_dy)
    beta = math.atan2(g.pen_dy, g.l2 + g.pen_dx)
    # 2. A2 : croisement des cercles autour de A1 et du stylo
    a2 = circle_intersection((0.0, 0.0), g.l1, (x, y), lp, left=True)
    if a2 is None:
        return None
    # 3. A3 : on part de A2, dans la direction de l'avant-bras gauche
    theta2 = math.atan2(y - a2[1], x - a2[0]) - beta
    a3 = (a2[0] + g.l2 * math.cos(theta2), a2[1] + g.l2 * math.sin(theta2))
    # 4. A4 : croisement des cercles autour de A5 et de A3
    a4 = circle_intersection((g.l0, 0.0), g.l4, a3, g.l3, left=False)
    if a4 is None:
        return None
    # 5. Angles des deux moteurs
    q1 = math.atan2(a2[1], a2[0])
    q4 = math.atan2(a4[1], a4[0] - g.l0)
    return (q1, q4)
