.. _c03_gtest_ex03:

#################################################
Exercice 3 — Vérifier qu'un test détecte un bug
#################################################


**Énoncé**
   Implémentez le modèle direct en plaçant volontairement la pointe du stylo en ``A3``.
   Retrouvez-vous les écarts de 26,4 mm et de 1,1·10\ :sup:`-12` m montrés plus haut ?
   Lesquels des 4 tests de ``ForwardKinematics`` détectent le bug, et lequel passe malgré lui ?

**Réponse**
    Le MGD calcule correctement la position de ``A3``, puis la renvoie telle quelle : le décalage
    entre ``A3`` et la pointe du stylo est volontairement oublié.

    On retrouve bien les deux écarts : 26,38 mm en x pour ``HomeConfiguration``, et
    1,13·10\ :sup:`-12` m entre le point calculé et ``A3`` pour ``PenOffsetIsTakenIntoAccount``.

3 tests sur 4 détectent le bug :

.. list-table::
   :header-rows: 1
   :widths: 40 12 48

   * - Test
     - Résultat
     - Ce qu'il dit du bug
   * - ``HomeConfiguration``
     - Échoue
     - La position est fausse en *home* : 26,38 mm en x et 1,00 mm en y.
   * - ``MatchesMujocoSimulation``
     - Échoue
     - La position est fausse dans les 16 configurations testées.
   * - ``PenOffsetIsTakenIntoAccount``
     - Échoue
     - Le point calculé est confondu avec ``A3`` : le décalage du stylo est oublié.
   * - ``UnassemblableConfigurationReturnsNullopt``
     - **Passe**
     - Rien : il vérifie qu'une solution existe ou non, jamais sa valeur.

Les deux premiers tests disent seulement que le résultat est faux. Seul
``PenOffsetIsTakenIntoAccount`` en donne la **cause**.

``UnassemblableConfigurationReturnsNullopt`` passe malgré le bug, parce que la fermeture de la
chaîne est correctement calculée. L'erreur porte sur la dernière étape, de ``A3`` au stylo, qui
ne change rien à l'existence d'une solution.


Intérêt de la question
======================

Casser volontairement le code pour savoir ce que chaque test est capable de voir. Un test ne
détecte que les bugs qui touchent la propriété qu'il vérifie : c'est pourquoi on en combine
plusieurs.

*********
Preuves
*********

Dans le conteneur Docker, on recompile avec le MGD faux, puis on lance les 4 tests
``ForwardKinematics`` :

.. literalinclude:: preuves/ex03_sortie_forward_kinematics.txt
   :language: text
   :caption: Sortie complète de la compilation et de ``test_kinematics_cpp --gtest_filter='ForwardKinematics.*'``

Code modifié
============

Le MGD volontairement faux :

.. literalinclude:: preuves/ex03_kinematics_mgd_faux.cpp
   :language: cpp
   :lines: 12-39
   :caption: src/kinematics.cpp, modifié pour l'exercice

Le test qui donne la cause et celui qui passe malgré le bug
(`test_kinematics.cpp, lignes 131 à 146`_) :

.. code-block:: cpp
   :caption: test/test_kinematics.cpp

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

***********
À retenir
***********

- Un test utile **échoue** quand on casse le code qu'il est censé protéger.
- Un bon test ne dit pas seulement « c'est faux » : il aide à trouver la cause.
- Vérifier qu'un résultat **existe** ne dit rien sur sa **justesse**.
- Toujours recompiler avant de conclure : sinon, on teste l'ancien code.

.. _test_kinematics.cpp, lignes 131 à 146: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp#L131-L146
