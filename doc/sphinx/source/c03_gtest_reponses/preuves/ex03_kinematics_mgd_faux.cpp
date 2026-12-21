// Modèles géométriques du système 5 barres — À IMPLÉMENTER.
// Voir include/five_bars_kinematics/kinematics.hpp pour les conventions.

#include "five_bars_kinematics/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace five_bars_kinematics
{

// EXERCICE 3 (p03s02) : modèle direct VOLONTAIREMENT FAUX.
// La fermeture de la chaîne en A3 et le mode d'assemblage sont corrects, mais la
// fonction renvoie A3 au lieu de la pointe du stylo (décalage pen_dx, pen_dy oublié).
std::optional<PenPosition> forwardKinematics(const JointAngles & q, const Geometry & geometry)
{
  // Extrémités des bras moteurs.
  const double a2x = geometry.l1 * std::cos(q.q1);
  const double a2y = geometry.l1 * std::sin(q.q1);
  const double a4x = geometry.l0 + geometry.l4 * std::cos(q.q4);
  const double a4y = geometry.l4 * std::sin(q.q4);

  // A3 est à l'intersection du cercle (A2, l2) et du cercle (A4, l3).
  const double d = std::hypot(a4x - a2x, a4y - a2y);
  if (d <= 0.0 || d > geometry.l2 + geometry.l3 || d < std::abs(geometry.l2 - geometry.l3)) {
    return std::nullopt;  // la chaîne ne peut pas se fermer
  }
  const double ex = (a4x - a2x) / d;  // vecteur unitaire A2 -> A4
  const double ey = (a4y - a2y) / d;
  const double a = (geometry.l2 * geometry.l2 - geometry.l3 * geometry.l3 + d * d) / (2.0 * d);
  const double h = std::sqrt(std::max(geometry.l2 * geometry.l2 - a * a, 0.0));

  // Mode d'assemblage : A3 à GAUCHE du vecteur A2 -> A4.
  const double a3x = a2x + a * ex - h * ey;
  const double a3y = a2y + a * ey + h * ex;

  // BUG VOLONTAIRE : le décalage du stylo n'est pas appliqué.
  return PenPosition{a3x, a3y};
}

std::optional<JointAngles> inverseKinematics(const PenPosition & /*p*/, const Geometry & /*geometry*/)
{
  // TODO : implémenter le modèle géométrique inverse.
  return std::nullopt;
}

}  // namespace five_bars_kinematics
