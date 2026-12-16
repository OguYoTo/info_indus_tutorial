.. _c03_gtest_ex01:

##################################################
Exercice 1 — Prendre la mesure de l'état initial
##################################################


**Énoncé** Compilez le projet et lancez ``test_kinematics_cpp``. Combien de tests passent ? Lesquels, et pourquoi ceux-là ?

**Réponse** 2 tests passent sur 10.Ce sont les deux tests de la suite ``SimulationHarness``, le banc
d'essai :

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Test
     - Ce qu'il vérifie
   * - ``HomePenPositionMatchesCad``
     - En position *home*, la pointe du stylo simulée est en (73,45 mm ; 202,20 mm), à 1 mm
       près : le modèle MuJoCo est cohérent avec la CAO.
   * - ``SimulationTracksCommands``
     - Avec la consigne q1 = 120°, q4 = 50°, les servos simulés atteignent les angles demandés
       à 10\ :sup:`-4` rad près.


Ce sont les seuls tests qui **n'appellent pas le code à écrire**. Ils interrogent uniquement
la simulation (``sim_->penPosition()``, ``simulate()``), qui est fournie et complète.

Leur rôle est de vérifier **l'oracle**, c'est-à-dire la référence à laquelle les modèles
géométriques seront comparés. Puisqu'ils passent, un échec ultérieur des tests de cinématique
viendra du code à écrire, et non du banc d'essai.


Les 4 tests ``ForwardKinematics.*`` et les 4 tests ``InverseKinematics.*`` testent les fonctions du modèle géométrique direct et inverse, pas encore implémentés.
Même les deux tests de cas impossible (``UnassemblableConfigurationReturnsNullopt`` et
``UnreachablePointReturnsNullopt``) échouent : ils vérifient d'abord un cas valide, qu'une
fonction qui renvoie toujours ``nullopt`` ne peut pas satisfaire.


Intérêt de la question
===========================================

Vérifier que le banc d'essai fonctionne, et que la simulation est conforme à la CAO. Les 8 échecs forment
exactement la liste du travail à faire. 

*********
Preuves
*********

Dans le conteneur Docker, on lance le lot de test lié à kinematics:

.. code-block:: bash

   ./build/five_bars_kinematics/test_kinematics_cpp

.. literalinclude:: preuves/ex01_sortie_test_kinematics_cpp.txt
   :language: text
   :caption: Sortie complète de ``test_kinematics_cpp``, code dans son état livré

Code
====

Les deux tests du banc d'essai n'utilisent que la simulation
(`test_kinematics.cpp, lignes 91 à 104`_) :

.. code-block:: cpp
   :caption: test/test_kinematics.cpp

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

Le code à écrire, dans son état livré (`kinematics.cpp, lignes 9 à 19`_) :

.. code-block:: cpp
   :caption: src/kinematics.cpp

   std::optional<PenPosition> forwardKinematics(const JointAngles & /*q*/, const Geometry & /*geometry*/)
   {
     return std::nullopt;
   }

   std::optional<JointAngles> inverseKinematics(const PenPosition & /*p*/, const Geometry & /*geometry*/)
   {
     return std::nullopt;
   }

Un test de « cas impossible » commence par un cas possible
(`test_kinematics.cpp, lignes 141 à 146`_) :

.. code-block:: cpp
   :caption: test/test_kinematics.cpp

   TEST_F(ForwardKinematics, UnassemblableConfigurationReturnsNullopt)
   {
     EXPECT_TRUE(forwardKinematics({deg(110), deg(60)}, geometry_).has_value());
     // Bras croisés : |A2A4| < |l2 - l3|, la chaîne ne peut pas se fermer.
     EXPECT_FALSE(forwardKinematics({deg(30), deg(150)}, geometry_).has_value());
   }

***********
À retenir
***********

- En développement piloté par les tests, l'état initial **doit** échouer. Un échec « sain »
  dit seulement que le code n'existe pas encore : ici, tous les messages portent sur
  ``has_value()``.
- Avant de juger un code avec un oracle, on **teste l'oracle** : c'est le rôle des tests
  ``SimulationHarness``.
- Un test de cas d'erreur bien écrit vérifie aussi un cas valide, sinon une fonction vide le
  ferait passer.

.. _test_kinematics.cpp, lignes 91 à 104: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp#L91-L104
.. _kinematics.cpp, lignes 9 à 19: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/src/kinematics.cpp#L9-L19
.. _test_kinematics.cpp, lignes 141 à 146: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp#L141-L146
