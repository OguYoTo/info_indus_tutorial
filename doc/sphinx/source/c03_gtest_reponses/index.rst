.. _c03_gtest_reponses:

#####################################################
Réponses aux exercices : tests C++ avec Google Test
#####################################################

Ce chapitre rassemble les réponses aux six exercices de la page
`Écrire des tests C++ avec Google Test`_ du tutoriel *Informatique industrielle avec ROS 2*
(chapitre 3, « Tester le code »).

*********
Intérêt
*********

Ces exercices demandent peu de code. Ils demandent surtout de **mettre les tests à l'épreuve**.
Un test qui passe ne prouve rien tant qu'on n'a pas vérifié :

- qu'il **échoue** quand le code est faux, et pour la **bonne raison** ;
- qu'il reste **sensible** aux petites erreurs, ce qui dépend de sa tolérance ;
- qu'il **ne dépend pas** des tests lancés avant lui.

Le support est la simulation MuJoCo du système 5 barres. Les modèles géométriques direct (MGD)
et inverse (MGI) sont à écrire, et les tests sont fournis avant le code : au départ, ils
échouent. La simulation sert d'**oracle**, c'est-à-dire de référence à laquelle le code est
comparé.

Chaque réponse donne les commandes lancées et les sorties obtenues, pour que l'on puisse
refaire le raisonnement et le vérifier.

***************
Les questions
***************

.. list-table::
   :header-rows: 1
   :widths: 5 30 65

   * - N°
     - Exercice
     - Ce qu'il met à l'épreuve
   * - 1
     - Prendre la mesure de l'état initial
     - Lire un état « rouge » : quels tests passent avant d'écrire le code, et pourquoi
       ceux-là.
   * - 2
     - Isoler un test
     - Lancer un seul test avec ``--gtest_filter`` et choisir le premier test à faire passer.
   * - 3
     - Vérifier qu'un test détecte un bug
     - Introduire volontairement un bug dans le MGD : quels tests le détectent, et lequel donne
       un diagnostic plutôt qu'un simple verdict.
   * - 4
     - Casser une tolérance
     - Passer ``kPosTol`` de 0,1 mm à 2 mm : ce qu'une tolérance trop large rend invisible.
   * - 5
     - Ajouter un test
     - Tester les limites articulaires du MGI : quand un nouveau test oblige à changer la
       spécification.
   * - 6
     - Supprimer une protection
     - Retirer ``sim_->reset()`` de ``SetUp()`` : indépendance des tests et ordre d'exécution.

******************
Le code concerné
******************

Les fichiers ci-dessous appartiennent au dépôt du tutoriel, dans
``mujoco/five_bars_ws/src/``. Les liens pointent vers le commit ``23421c3``, celui sur
lequel les réponses ont été établies.

.. list-table::
   :header-rows: 1
   :widths: 40 45 15

   * - Fichier
     - Rôle
     - Exercices
   * - `five_bars_kinematics/test/test_kinematics.cpp`_
     - Les tests Google Test : la *fixture* ``MujocoFixture`` (``SetUp()``, ``simulate()``),
       la tolérance ``kPosTol`` et les suites ``SimulationHarness``, ``ForwardKinematics`` et
       ``InverseKinematics``.
     - 1 à 6
   * - `five_bars_kinematics/src/kinematics.cpp`_
     - Le MGD et le MGI à écrire, livrés vides (``return std::nullopt;``).
     - 1, 3, 5
   * - `five_bars_kinematics/include/five_bars_kinematics/kinematics.hpp`_
     - La spécification des fonctions (leur contrat).
     - 5
   * - `five_bars_kinematics/test/mujoco_five_bars.hpp`_
     - La simulation MuJoCo sans affichage qui sert d'oracle aux tests.
     - 1, 2, 6
   * - `five_bars_description/config/geometry.yaml`_
     - La géométrie du robot, la configuration *home* et les débattements des servos.
     - 2, 5
   * - `five_bars_description/mjcf/five_bars.xml`_
     - Le modèle MuJoCo, dont la plage de consigne des servos (``ctrlrange``).
     - 5

Les exercices 3, 4 et 6 modifient le code **temporairement**, pour casser volontairement un
test, et le remettent en état ensuite. L'exercice 5 l'étend durablement : un nouveau test,
et une nouvelle variante du MGI qui prend en compte les débattements.

****************************
Le rôle de chaque test
****************************

Le fichier ``test_kinematics.cpp`` livré contient 10 tests, répartis en trois suites. L'exercice 5
en ajoute un onzième. Chacun est responsable d'une propriété précise.

.. list-table::
   :header-rows: 1
   :widths: 38 62

   * - Test
     - Ce qu'il garantit
   * - **SimulationHarness**
     - **Le banc d'essai est fiable** (n'utilise pas le code à écrire)
   * - ``HomePenPositionMatchesCad``
     - En position *home*, le stylo simulé est à la position mesurée sur la CAO, à 1 mm près.
   * - ``SimulationTracksCommands``
     - Les servos simulés atteignent les angles demandés, à 10\ :sup:`-4` rad près.
   * - **ForwardKinematics**
     - **Le MGD est juste** (des angles vers la position du stylo)
   * - ``HomeConfiguration``
     - Le MGD donne la position simulée du stylo en *home*, à 0,1 mm près : le cas le plus simple.
   * - ``MatchesMujocoSimulation``
     - Le MGD reste juste dans 16 configurations, à 0,1 mm près.
   * - ``PenOffsetIsTakenIntoAccount``
     - Le décalage entre ``A3`` et la pointe du stylo est bien pris en compte.
   * - ``UnassemblableConfigurationReturnsNullopt``
     - Le MGD renvoie ``nullopt`` si la chaîne ne peut pas se fermer, et une solution sinon.
   * - **InverseKinematics**
     - **Le MGI est juste** (de la position du stylo vers les angles)
   * - ``MatchesMujocoSimulation``
     - Le MGI retrouve les angles simulés dans 16 configurations, à 10\ :sup:`-3` rad près.
   * - ``ReachesTargetsInSimulation``
     - Avec les angles calculés par le MGI, le stylo simulé atteint 12 cibles de la zone de dessin,
       à 0,5 mm près.
   * - ``InverseOfForwardIsIdentity``
     - Le MGI annule le MGD : on retrouve les angles de départ, à 10\ :sup:`-9` rad près.
   * - ``UnreachablePointReturnsNullopt``
     - Le MGI renvoie ``nullopt`` pour un point hors d'atteinte, et une solution pour un point
       atteignable.
   * - ``AcceptedPointsRespectJointLimits`` (:ref:`exercice 5 <c03_gtest_ex05>`)
     - Le MGI avec limites n'accepte un point que si ses angles respectent les débattements des
       servos.

*****************************
Organisation des réponses
*****************************

Chaque réponse suit le même plan :

#. **Énoncé** : rappel de la question posée dans le tutoriel.
#. **Réponse** : la réponse argumentée.
#. **Preuves** : les commandes, les extraits de sortie et les extraits de code qui la justifient.
#. **À retenir** : la notion à garder.

Environnement utilisé : Windows avec WSL 2 (Ubuntu 24.04), le conteneur Docker du projet et
ROS 2 Jazzy.

.. toctree::
   :maxdepth: 1
   :caption: Réponses

   ex01_etat_initial
   ex02_isoler_un_test
   ex03_test_detecte_un_bug
   ex04_casser_une_tolerance
   ex05_ajouter_un_test
   ex06_supprimer_une_protection

.. _Écrire des tests C++ avec Google Test: https://yguel.github.io/informatique_industrielle_avec_ROS2/c03_test_your_code/p03s02_write_tests_with_gtest.html
.. _five_bars_kinematics/test/test_kinematics.cpp: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.cpp
.. _five_bars_kinematics/src/kinematics.cpp: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/src/kinematics.cpp
.. _five_bars_kinematics/include/five_bars_kinematics/kinematics.hpp: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/include/five_bars_kinematics/kinematics.hpp
.. _five_bars_kinematics/test/mujoco_five_bars.hpp: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_kinematics/test/mujoco_five_bars.hpp
.. _five_bars_description/config/geometry.yaml: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_description/config/geometry.yaml
.. _five_bars_description/mjcf/five_bars.xml: https://github.com/yguel/informatique_industrielle_avec_ROS2/blob/23421c32fa2c30591ff2855b436d08403e44901e/mujoco/five_bars_ws/src/five_bars_description/mjcf/five_bars.xml
