// Modèles géométriques du système 5 barres.
// Voir include/five_bars_kinematics/kinematics.hpp pour les conventions.

#include "five_bars_kinematics/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace five_bars_kinematics
{

namespace
{

struct Point
{
  double x;
  double y;
};

/// Intersection du cercle (c1, r1) et du cercle (c2, r2).
/// left = true : le point à GAUCHE du vecteur c1 -> c2 ; false : celui à DROITE.
/// std::nullopt si les cercles ne se coupent pas (ou sont concentriques).
std::optional<Point> circleIntersection(Point c1, double r1, Point c2, double r2, bool left)
{
  const double d = std::hypot(c2.x - c1.x, c2.y - c1.y);
  if (d <= 0.0 || d > r1 + r2 || d < std::abs(r1 - r2)) {
    return std::nullopt;
  }
  const double ex = (c2.x - c1.x) / d;  // vecteur unitaire c1 -> c2
  const double ey = (c2.y - c1.y) / d;
  const double a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);  // projection sur c1 -> c2
  const double h = std::sqrt(std::max(r1 * r1 - a * a, 0.0));  // distance à la droite c1c2
  const double s = left ? 1.0 : -1.0;  // (-ey, ex) est la normale à gauche
  return Point{c1.x + a * ex - s * h * ey, c1.y + a * ey + s * h * ex};
}

}  // namespace

std::optional<PenPosition> forwardKinematics(const JointAngles & q, 
                                            const Geometry & geometry)
{
  // Extrémités des bras moteurs.
  const Point a2{geometry.l1 * std::cos(q.q1), geometry.l1 * std::sin(q.q1)};
  const Point a4{geometry.l0 + geometry.l4 * std::cos(q.q4), geometry.l4 * std::sin(q.q4)};

  // Fermeture de la chaîne : A3 sur le cercle (A2, l2) et le cercle (A4, l3),
  // à GAUCHE du vecteur A2 -> A4 (mode d'assemblage du robot).
  const auto a3 = circleIntersection(a2, geometry.l2, a4, geometry.l3, true);
  if (!a3) {
    return std::nullopt;
  }

  // Pointe du stylo : P = A3 + pen_dx * u2 + pen_dy * v2.
  const double ux = (a3->x - a2.x) / geometry.l2;
  const double uy = (a3->y - a2.y) / geometry.l2;
  return PenPosition{
    a3->x + geometry.pen_dx * ux - geometry.pen_dy * uy,
    a3->y + geometry.pen_dx * uy + geometry.pen_dy * ux};
}

// Surcharge 1 : on ne vérifie pas les limites des servos.
std::optional<JointAngles> inverseKinematics(const PenPosition & p, 
                                            const Geometry & geometry)
{
  // Le stylo est fixe dans le repère de l'avant-bras gauche : vu de A2, il est à la
  // distance lp, sous l'angle beta par rapport à la direction A2 -> A3.
  const double lp = std::hypot(geometry.l2 + geometry.pen_dx, geometry.pen_dy);
  const double beta = std::atan2(geometry.pen_dy, geometry.l2 + geometry.pen_dx);

  // 1. A2 sur le cercle (A1, l1) et le cercle (P, lp), à GAUCHE du vecteur A1 -> P.
  const Point a1{0.0, 0.0};
  const Point pen{p.x, p.y};
  const auto a2 = circleIntersection(a1, geometry.l1, pen, lp, true);
  if (!a2) {
    return std::nullopt;
  }

  // 2. A3 : la direction A2 -> A3 est celle de A2 -> P, tournée de -beta.
  const double theta2 = std::atan2(p.y - a2->y, p.x - a2->x) - beta;
  const Point a3{a2->x + geometry.l2 * std::cos(theta2), a2->y + geometry.l2 * std::sin(theta2)};

  // 3. A4 sur le cercle (A5, l4) et le cercle (A3, l3), à DROITE du vecteur A5 -> A3.
  const Point a5{geometry.l0, 0.0};
  const auto a4 = circleIntersection(a5, geometry.l4, a3, geometry.l3, false);
  if (!a4) {
    return std::nullopt;
  }

  // Angles absolus des bras, dans ]-pi, pi].
  return JointAngles{std::atan2(a2->y, a2->x), std::atan2(a4->y, a4->x - geometry.l0)};
}

// Surcharge 2 : on vérifie les limites des servos.
std::optional<JointAngles> inverseKinematics(
                                       const PenPosition & p, 
                                       const Geometry & geometry, 
                                       const JointLimits & limits)
{
  // renvoie std::nullopt si le point est inatteignable 
  // ou si les angles calculés sont hors limites.
  const auto q = inverseKinematics(p, geometry);
  if (!q || !withinLimits(*q, limits)) {
    return std::nullopt;
  }
  return q;
}


bool withinLimits(const JointAngles & q, const JointLimits & limits)
{
  return q.q1 >= limits.q1_min && q.q1 <= limits.q1_max &&
         q.q4 >= limits.q4_min && q.q4 <= limits.q4_max;
}

}  // namespace five_bars_kinematics
