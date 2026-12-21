.. _c03_gtest_ex06:

########################################
Exercice 6 — Supprimer une protection
########################################


**Énoncé**
   Enlevez le ``sim_->reset()`` de ``SetUp()`` et relancez toute la suite, puis chaque test
   isolément avec ``--gtest_filter``. Expliquez les différences observées.

**Réponse**

**Aucune différence n'apparaît** : sans ce ``reset()``, les 11 tests passent toujours, ensemble
comme suite par suite. Trois raisons l'expliquent :

#. Chaque suite crée sa propre simulation, qui démarre en position *home*.
#. ``simulate()`` appelle déjà ``reset()`` avant chaque mouvement.
#. ``HomePenPositionMatchesCad``, le seul test qui exige que le robot soit en *home*, s'exécute en
   premier dans sa suite.

La protection manque pourtant bien : c'est **l'ordre des tests** qui le cache. On le voit en le
mélangeant avec ``--gtest_shuffle``. Sur 10 lancements de ``SimulationHarness`` :

.. list-table::
   :header-rows: 1
   :widths: 50 20 30

   * - Ordre d'exécution
     - Lancements
     - ``HomePenPositionMatchesCad``
   * - En premier
     - 5
     - Passe
   * - Après ``SimulationTracksCommands``
     - 5
     - **Échoue**

``SimulationTracksCommands`` laisse le robot en q1 = 120°, q4 = 50°. Sans ``reset()``, le test
suivant démarre dans cette position : le stylo est à 14,1 mm en x et 30,7 mm en y de l'endroit
attendu. Le code testé n'a pas changé, seul l'ordre a changé.


Intérêt de la question
======================

Un test doit donner le même résultat seul, en premier ou après n'importe quel autre. ``SetUp()``
le garantit en remettant la simulation dans un état connu avant chaque test, y compris pour ceux
qu'on ajoutera plus tard.

*********
Preuves
*********

Dans le conteneur Docker, sans le ``reset()`` de ``SetUp()``, on lance toute la suite, puis chaque
suite séparément :

.. literalinclude:: preuves/ex06_sortie_sans_reset.txt
   :language: text
   :caption: Sortie complète, dans l'ordre par défaut

On mélange ensuite l'ordre des tests, 10 fois de suite :

.. literalinclude:: preuves/ex06_sortie_shuffle.txt
   :language: text
   :caption: Sortie complète avec ``--gtest_shuffle --gtest_repeat=10``

Code
====

La ligne retirée pour l'exercice, puis remise ensuite, est le ``sim_->reset()`` de ``SetUp()``.
``simulate()`` en contient un second, qui masque son absence
(`test_kinematics.cpp, lignes 61 à 81`_) :

.. code-block:: cpp
   :caption: test/test_kinematics.cpp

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
       sim_->reset();
       EXPECT_TRUE(sim_->settle(q1, q4)) << "la simulation n'a pas convergé";
       EXPECT_LT(sim_->closureError(), 1e-6) << "chaîne non fermée dans la simulation";
       return {sim_->measuredAngles(), sim_->penPosition()};
     }

***********
À retenir
***********

- Un test doit passer **seul et dans n'importe quel ordre**.
- L'ordre par défaut peut cacher une dépendance entre tests : ``--gtest_shuffle`` la révèle.
- Pour rejouer un échec, relancer avec ``--gtest_shuffle --gtest_random_seed=N``, où ``N`` est la
  graine affichée.

.. _test_kinematics.cpp, lignes 61 à 81: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp#L61-L81
