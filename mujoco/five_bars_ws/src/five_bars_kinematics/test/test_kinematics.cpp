// Tests unitaires (Google Test) des modèles géométriques direct/inverse du 5 barres.
//
// La vérité terrain est fournie par la simulation MuJoCo HEADLESS (voir mujoco_five_bars.hpp).
// Ces tests ÉCHOUENT tant que src/kinematics.cpp n'est pas implémenté ; seuls les
// tests "SimulationHarness.*" (qui valident le banc de test) passent.
//
//   colcon test --packages-select five_bars_kinematics && colcon test-result --verbose
//   # ou : ./build/five_bars_kinematics/test_kinematics_cpp --gtest_color=yes

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <tuple>
#include <vector>

#include "five_bars_kinematics/kinematics.hpp"
#include "mujoco_five_bars.hpp"

using five_bars_kinematics::forwardKinematics;
using five_bars_kinematics::Geometry;
using five_bars_kinematics::inverseKinematics;
using five_bars_kinematics::JointAngles;
using five_bars_kinematics::JointLimits;
using five_bars_kinematics::PenPosition;
using five_bars_test::MujocoFiveBars;

namespace
{
constexpr double kPosTol = 1e-4;     // 0.1 mm entre modèle et simulation
constexpr double kAngleTol = 1e-3;   // rad
constexpr double kReachTol = 5e-4;   // 0.5 mm après asservissement simulé

double deg(double d) {return d * M_PI / 180.0;}
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// Configurations de test (degrés) : mode d'assemblage du robot, loin des singularités.
std::vector<std::tuple<double, double>> jointGrid()
{
  std::vector<std::tuple<double, double>> g;
  for (double q1 : {90.0, 110.0, 130.0, 150.0}) {
    for (double q4 : {20.0, 40.0, 60.0, 80.0}) {
      g.emplace_back(q1, q4);
    }
  }
  return g;
}

// Zone de dessin (m).
std::vector<PenPosition> xyTargets()
{
  std::vector<PenPosition> t;
  for (double x : {0.02, 0.04, 0.06, 0.08}) {
    for (double y : {0.13, 0.15, 0.17}) {
      t.push_back({x, y});
    }
  }
  return t;
}
}  // namespace

// Une simulation partagée par toute la suite (chargement du MJCF une seule fois).
class MujocoFixture : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {sim_ = std::make_unique<MujocoFiveBars>();}
  static void TearDownTestSuite() {sim_.reset();}

  void SetUp() override
  {
    sim_->reset();
    geometry_ = sim_->geometry();
  }

  /// Asservit (q1, q4) depuis 'home' ; renvoie les angles mesurés et la position du stylo.
  std::pair<JointAngles, PenPosition> simulate(double q1, double q4)
  {
    sim_->reset(); // redondance pour garantir que chaque test part de la même configuration
    EXPECT_TRUE(sim_->settle(q1, q4)) << "la simulation n'a pas convergé";
    EXPECT_LT(sim_->closureError(), 1e-6) << "chaîne non fermée dans la simulation";
    return {sim_->measuredAngles(), sim_->penPosition()};
  }

  static std::unique_ptr<MujocoFiveBars> sim_;
  Geometry geometry_{};
};
std::unique_ptr<MujocoFiveBars> MujocoFixture::sim_;

// ------------------------------------------------------------- banc de test (passe)
using SimulationHarness = MujocoFixture;

TEST_F(SimulationHarness, HomePenPositionMatchesCad)
{
  const auto pen = sim_->penPosition();
  EXPECT_NEAR(pen.x, 0.07345, 1e-3);
  EXPECT_NEAR(pen.y, 0.20220, 1e-3);
}

TEST_F(SimulationHarness, SimulationTracksCommands)
{
  const auto [q, pen] = simulate(deg(120), deg(50));
  (void)pen;
  EXPECT_NEAR(q.q1, deg(120), 1e-4);
  EXPECT_NEAR(q.q4, deg(50), 1e-4);
}

// --------------------------------------------------------------- modèle direct
using ForwardKinematics = MujocoFixture;

TEST_F(ForwardKinematics, HomeConfiguration)
{
  const auto q = sim_->measuredAngles();
  const auto pen = sim_->penPosition();
  const auto p = forwardKinematics(q, geometry_);
  ASSERT_TRUE(p.has_value()) << "forwardKinematics n'a pas renvoyé de solution";
  EXPECT_NEAR(p->x, pen.x, kPosTol);
  EXPECT_NEAR(p->y, pen.y, kPosTol);
}

TEST_F(ForwardKinematics, MatchesMujocoSimulation)
{
  for (const auto & [q1d, q4d] : jointGrid()) {
    SCOPED_TRACE(testing::Message() << "q1=" << q1d << "° q4=" << q4d << "°");
    const auto [q, pen] = simulate(deg(q1d), deg(q4d));
    const auto p = forwardKinematics(q, geometry_);
    ASSERT_TRUE(p.has_value()) << "configuration atteignable déclarée impossible";
    EXPECT_NEAR(p->x, pen.x, kPosTol);
    EXPECT_NEAR(p->y, pen.y, kPosTol);
  }
}

TEST_F(ForwardKinematics, PenOffsetIsTakenIntoAccount)
{
  // Le stylo n'est PAS en A3 : un modèle qui l'oublie doit échouer ici.
  const auto p = forwardKinematics(sim_->measuredAngles(), geometry_);
  ASSERT_TRUE(p.has_value());
  const auto a3 = sim_->siteXY("A3_link2");
  EXPECT_NEAR(
    std::hypot(p->x - a3[0], p->y - a3[1]), std::hypot(geometry_.pen_dx, geometry_.pen_dy), kPosTol);
}

TEST_F(ForwardKinematics, UnassemblableConfigurationReturnsNullopt)
{
  EXPECT_TRUE(forwardKinematics({deg(110), deg(60)}, geometry_).has_value());
  // Bras croisés : |A2A4| < |l2 - l3|, la chaîne ne peut pas se fermer.
  EXPECT_FALSE(forwardKinematics({deg(30), deg(150)}, geometry_).has_value());
}

// --------------------------------------------------------------- modèle inverse
using InverseKinematics = MujocoFixture;

TEST_F(InverseKinematics, MatchesMujocoSimulation)
{
  for (const auto & [q1d, q4d] : jointGrid()) {
    SCOPED_TRACE(testing::Message() << "q1=" << q1d << "° q4=" << q4d << "°");
    const auto [q, pen] = simulate(deg(q1d), deg(q4d));
    const auto r = inverseKinematics(pen, geometry_);
    ASSERT_TRUE(r.has_value()) << "point atteignable déclaré inatteignable";
    EXPECT_NEAR(wrap(r->q1 - q.q1), 0.0, kAngleTol);
    EXPECT_NEAR(wrap(r->q4 - q.q4), 0.0, kAngleTol);
  }
}

TEST_F(InverseKinematics, ReachesTargetsInSimulation)
{
  // IK -> consignes des servos simulés -> le stylo doit arriver sur la cible.
  for (const auto & target : xyTargets()) {
    SCOPED_TRACE(testing::Message() << "cible x=" << target.x << " y=" << target.y);
    const auto r = inverseKinematics(target, geometry_);
    ASSERT_TRUE(r.has_value());
    const auto [q, pen] = simulate(r->q1, r->q4);
    (void)q;
    EXPECT_LT(std::hypot(pen.x - target.x, pen.y - target.y), kReachTol);
  }
}

TEST_F(InverseKinematics, InverseOfForwardIsIdentity)
{
  for (const auto & [q1d, q4d] : jointGrid()) {
    SCOPED_TRACE(testing::Message() << "q1=" << q1d << "° q4=" << q4d << "°");
    const auto p = forwardKinematics({deg(q1d), deg(q4d)}, geometry_);
    ASSERT_TRUE(p.has_value());
    const auto r = inverseKinematics(*p, geometry_);
    ASSERT_TRUE(r.has_value());
    EXPECT_NEAR(wrap(r->q1 - deg(q1d)), 0.0, 1e-9);
    EXPECT_NEAR(wrap(r->q4 - deg(q4d)), 0.0, 1e-9);
  }
}

TEST_F(InverseKinematics, UnreachablePointReturnsNullopt)
{
  EXPECT_TRUE(inverseKinematics({0.07, 0.17}, geometry_).has_value());
  EXPECT_FALSE(inverseKinematics({0.5, 0.5}, geometry_).has_value());  // trop loin
  EXPECT_FALSE(inverseKinematics({0.0, 0.0}, geometry_).has_value());  // sur l'axe moteur
}



// ------------------------------------------- débattements (exercice 5 de p03s02)
namespace
{
// Débattements lus dans le modèle MuJoCo (attribut range des pivots moteurs), qui est
// généré depuis la section `limits` de geometry.yaml.
JointLimits jointLimits(const mjModel * m)
{
  const int j1 = mj_name2id(m, mjOBJ_JOINT, "joint_q1");
  const int j4 = mj_name2id(m, mjOBJ_JOINT, "joint_q4");
  return {m->jnt_range[2 * j1], 
        m->jnt_range[2 * j1 + 1], 
        m->jnt_range[2 * j4], 
        m->jnt_range[2 * j4 + 1]};
}

// Vérification écrite ICI, indépendamment de five_bars_kinematics::withinLimits.
bool inside(const JointAngles & q, const JointLimits & l)
{
  return q.q1 >= l.q1_min && 
         q.q1 <= l.q1_max && 
         q.q4 >= l.q4_min && 
         q.q4 <= l.q4_max;
}
}  // namespace


TEST_F(InverseKinematics, AcceptedPointsRespectJointLimits)
{
  const JointLimits limits = jointLimits(sim_->model());

  // 0. L'oracle d'abord : les débattements du modèle sont ceux de geometry.yaml.
  // le modèle a-t-il bien les bornes de geometry.yaml ? 
  // Si quelqu'un régénère le MJCF avec d'autres bornes, on veut le savoir
  EXPECT_NEAR(limits.q1_min, deg(30), 1e-3);
  EXPECT_NEAR(limits.q1_max, deg(170), 1e-3);
  EXPECT_NEAR(limits.q4_min, deg(10), 1e-3);
  EXPECT_NEAR(limits.q4_max, deg(150), 1e-3);

  // 1. Un point atteignable géométriquement mais hors débattements (q4 ≈ -31°) est refusé.
  /*Les deux premières vérifications testent le cas de test lui-même : 
   le point doit être atteignable sans bornes, et vraiment hors bornes. 
   Sinon le dernier EXPECT_FALSE passerait pour une mauvaise raison. 
   ASSERT arrête le test si le point n'a pas de solution, car *geometric planterait ensuite.*/
  const PenPosition beyond{0.15, 0.12};
  const auto geometric = inverseKinematics(beyond, geometry_);
  ASSERT_TRUE(geometric.has_value()) << "le point doit être atteignable sans débattements";
  EXPECT_FALSE(inside(*geometric, limits)) << "le point doit sortir des débattements";
  EXPECT_FALSE(inverseKinematics(beyond, geometry_, limits).has_value());

  // 2. Toute la zone de dessin doit rester accessible : 
  // les débattements ne doivent rien y refuser. 
  for (const auto & target : xyTargets()) {
    SCOPED_TRACE(testing::Message() << "cible x=" << target.x << " y=" << target.y);
    EXPECT_TRUE(inverseKinematics(target, geometry_, limits).has_value());
  }

  // 3. Balayage de tout le plan, maille de 5 mm : un point est accepté SI ET SEULEMENT SI
  //    la solution géométrique existe et est dans les débattements. 
  // Ce qui fait +6°000 appel à inverseKinematics() et +6°000 vérifications de débattements.
  int accepted = 0;
  int rejected_by_limits = 0;
  for (int i = -40; i <= 60; ++i) {
    for (int j = 0; j <= 60; ++j) {
      const PenPosition p{0.005 * i, 0.005 * j};
      SCOPED_TRACE(testing::Message() << "x=" << p.x << " y=" << p.y);
      const auto g = inverseKinematics(p, geometry_);
      const auto r = inverseKinematics(p, geometry_, limits);
      if (r) {
        ++accepted;
        EXPECT_TRUE(inside(*r, limits)) << "point accepté hors débattements";
        ASSERT_TRUE(g.has_value());
        EXPECT_NEAR(r->q1, g->q1, 1e-12);  // les débattements ne changent pas la solution
        EXPECT_NEAR(r->q4, g->q4, 1e-12);
      } else if (g) {
        ++rejected_by_limits;
        EXPECT_FALSE(inside(*g, limits)) << "point refusé alors qu'il est dans les débattements";
      }
    }
  }
  // Le balayage doit exercer les deux cas, sinon il ne prouve rien.
  EXPECT_GT(accepted, 0);
  EXPECT_GT(rejected_by_limits, 0);
}
