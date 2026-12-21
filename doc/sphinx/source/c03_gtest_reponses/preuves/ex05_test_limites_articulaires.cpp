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
