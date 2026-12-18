.. _c03_gtest_ex02:

##################################
Exercice 2 — Isoler un test
##################################


**Énoncé**
   Avec ``--gtest_filter``, n'exécutez que ``ForwardKinematics.HomeConfiguration``. C'est le
   test par lequel commencer l'implémentation : expliquez pourquoi.

**Réponse**
   On exécute dans le conteneur :

.. code-block:: bash

   ./build/five_bars_kinematics/test_kinematics_cpp --gtest_filter='ForwardKinematics.HomeConfiguration'

Un seul test est exécuté. Il échoue sur ``forwardKinematics n'a pas renvoyé de solution`` :
c'est l'échec attendu, la fonction n'est pas encore écrite.

Le test prend la configuration de départ de la simulation (*home*), calcule la position du
stylo avec ``forwardKinematics`` à partir des angles mesurés, et exige qu'elle soit à 0,1 mm
(``kPosTol``) de la position simulée. La simulation MuJoCo sert de **vérité terrain**.

C'est le test par lequel commencer, parce qu'**il porte sur un seul cas, vérifiable à la main**. S'il échoue, il n'y a qu'une configuration à examiner, contre 16 pour ``MatchesMujocoSimulation``. D'autant plus qu'il ne dépend que du modèle direct. Il n'appelle pas le MGI et ne fait bouger aucun élément de l'oracle.


Intérêt de la question
======================

Appliquer le cycle du développement piloté par les tests : faire passer **un** test simple,
puis élargir aux balayages et aux cas d'erreur. ``--gtest_filter`` est l'outil qui permet de
travailler un test à la fois.

*********
Preuves
*********

Dans le conteneur Docker, sur le code dans son état livré :

.. literalinclude:: preuves/ex02_sortie_gtest_filter_home.txt
   :language: text
   :caption: Sortie complète de ``test_kinematics_cpp --gtest_filter='ForwardKinematics.HomeConfiguration'``

Les 964 ms du total viennent surtout du chargement du modèle MuJoCo, fait une fois par suite de
tests (``SetUpTestSuite``) ; le test lui-même prend 3 ms.

Code
====

Le test (`test_kinematics.cpp, lignes 109 à 117`_) :

.. code-block:: cpp
   :caption: test/test_kinematics.cpp

   TEST_F(ForwardKinematics, HomeConfiguration)
   {
     const auto q = sim_->measuredAngles();
     const auto pen = sim_->penPosition();
     const auto p = forwardKinematics(q, geometry_);
     ASSERT_TRUE(p.has_value()) << "forwardKinematics n'a pas renvoyé de solution";
     EXPECT_NEAR(p->x, pen.x, kPosTol);
     EXPECT_NEAR(p->y, pen.y, kPosTol);
   }

La tolérance (`test_kinematics.cpp, ligne 29`_) :

.. code-block:: cpp
   :caption: test/test_kinematics.cpp

   constexpr double kPosTol = 1e-4;     // 0.1 mm entre modèle et simulation

La configuration *home* (`geometry.yaml, lignes 26 à 32`_) :

.. code-block:: yaml
   :caption: five_bars_description/config/geometry.yaml

   # Configuration de l'assemblage CAO (état initial "home" de la simulation).
   # q1, q4 : angles ABSOLUS des bras par rapport à x0 (convention du schéma).
   # joint_A2, joint_A4 : angles RELATIFS des pivots passifs (avant-bras / bras),
   # approximatifs : la simulation referme exactement la chaîne au démarrage.
   reference_configuration:
     q1: 1.5707963         # 90.00°
     q4: 1.1504938         # 65.92°

***********
À retenir
***********

- Vérifier qu'un test échoue **pour la bonne raison** : lire le message, pas seulement le
  ``FAILED``.
- Commencer par le cas le plus simple, unique et calculable à la main, avant les balayages.
- ``--gtest_filter`` est l'outil quotidien du développement piloté par les tests : un test à
  la fois, puis toute la suite.

.. _test_kinematics.cpp, lignes 109 à 117: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp#L109-L117
.. _test_kinematics.cpp, ligne 29: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp#L29
.. _geometry.yaml, lignes 26 à 32: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_description/config/geometry.yaml#L26-L32
