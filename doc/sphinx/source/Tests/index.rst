.. _tests:

##########
Tests
##########

Cette page explique comment nous vérifions les :ref:`modèles géométriques <modeles_geometriques>` :
comment lancer les tests, ce que chacun vérifie, et ce qu'ils ne peuvent pas voir.

******************
Pourquoi tester ?
******************

Une erreur de signe ou un décalage oublié donne une position fausse, mais crédible. Elle ne se voit
pas en relisant le code. Un test appelle notre fonction avec des valeurs choisies et compare le
résultat à une référence.

Nous avons suivi un **développement guidé par les tests** :

1. les tests du cours existent avant le code, donc ils échouent ;
2. nous écrivons les fonctions ;
3. les tests passent.

L'historique du dépôt le montre : les tests échouent sur la
`PR 13 <https://github.com/OguYoTo/info_indus_tutorial/pull/13>`_, où les fonctions Python sont
encore vides, et passent sur la
`PR 14 <https://github.com/OguYoTo/info_indus_tutorial/pull/14>`_, où elles sont écrites.

*********************
Lancer les tests
*********************

Les tests Python se lancent sans ROS 2 et sans robot. Depuis la racine du dépôt, il faut d'abord
préparer l'environnement, une seule fois :

.. code-block:: bash

   python3 -m venv .venv
   source .venv/bin/activate
   pip install mujoco numpy pytest

Puis, dans chaque nouveau terminal, indiquer où se trouvent le code et le modèle du robot :

.. code-block:: bash

   source .venv/bin/activate
   export WS=$PWD/mujoco/five_bars_ws/src
   export PYTHONPATH=$WS/five_bars_mujoco:$WS/five_bars_kinematics
   export FIVE_BARS_MJCF=$WS/five_bars_description/mjcf/five_bars.xml

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Pour lancer
     - Commande
   * - Tous les tests
     - ``pytest -q $WS/five_bars_kinematics/test``
   * - Le modèle direct seul
     - ``pytest -q -k ForwardKinematics $WS/five_bars_kinematics/test``
   * - Notre test seul
     - ``pytest -q $WS/five_bars_kinematics/test/test_methode_algebrique.py``

**Résultat attendu** pour tous les tests : ``12 passed, 285 subtests passed``.

Un *subtest* est la même vérification répétée avec d'autres valeurs, par exemple un autre couple
d'angles.

**********************
La référence utilisée
**********************

Un test n'a de valeur que si la bonne réponse vient d'ailleurs que du code testé. Nous utilisons
trois références :

- **la simulation MuJoCo** : elle assemble les pièces du robot et calcule leur position sans
  utiliser nos formules ;
- **l'aller-retour** : angles, puis position, puis angles doit redonner les angles de départ ;
- **une seconde méthode de calcul**, algébrique.

**************************
Ce que chaque test vérifie
**************************

Tests du cours
==============

Ces 10 tests existent en Python (``test_kinematics.py``) et en C++ (``test_kinematics.cpp``).

.. list-table::
   :header-rows: 1
   :widths: 48 37 15

   * - Ce qui est vérifié
     - Comparé à
     - Tolérance
   * - **Simulation** : position de départ du stylo
     - Mesure sur la CAO
     - 1 mm
   * - **Simulation** : les moteurs atteignent les angles demandés
     - Angles demandés
     - 0,0001 rad
   * - **Direct** : position du stylo au départ
     - Simulation
     - 0,1 mm
   * - **Direct** : position du stylo pour 16 couples d'angles
     - Simulation
     - 0,1 mm
   * - **Direct** : le décalage du stylo est bien pris en compte
     - Distance entre A3 et le stylo
     - 0,1 mm
   * - **Direct** : un assemblage impossible est refusé
     - ``None``
     -
   * - **Inverse** : angles des moteurs pour 16 positions
     - Simulation
     - 0,001 rad
   * - **Inverse** : le robot simulé atteint 12 points de la zone de dessin
     - Point visé
     - 0,5 mm
   * - **Inverse** : aller-retour angles, position, angles
     - Angles de départ
     - 10\ :sup:`-9` rad
   * - **Inverse** : un point inatteignable est refusé
     - ``None``
     -

Les deux premiers vérifient la **simulation elle-même**. S'ils échouent, il faut les corriger
d'abord, car les autres résultats ne sont plus fiables.

Tests ajoutés par le groupe
===========================

- **En C++**, ``AcceptedPointsRespectJointLimits`` vérifie qu'un point accepté respecte les limites
  des moteurs. Il est décrit dans :ref:`c03_gtest_ex05`.
- **En Python**, ``test_methode_algebrique.py`` compare deux méthodes de calcul. Il est décrit
  ci-dessous.

********************************************
Notre test Python : deux méthodes de calcul
********************************************

Le code trouve le point A3 en croisant deux cercles. Notre test refait le calcul avec une équation du
second degré, écrite au départ sous MATLAB (voir :ref:`modeles_geometriques`). Les deux méthodes
doivent donner la même position du stylo.

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/test/test_methode_algebrique.py
   :language: python
   :pyobject: TestMethodeAlgebrique.test_meme_position_du_stylo
   :dedent:
   :caption: Comparaison des deux méthodes, dans test_methode_algebrique.py

**Ce qu'il apporte**

- Il couvre 225 couples d'angles, sur tout le débattement des moteurs : q1 de 30° à 170° et q4 de 10°
  à 150°. Le test du cours en couvre 16.
- Sa tolérance est de 10\ :sup:`-9` m. Elle peut être très faible, car les deux calculs sont exacts :
  seuls les arrondis de l'ordinateur les séparent.
- Il s'exécute en moins d'une seconde, sans simulation.

*************************************
Les tests détectent-ils les erreurs ?
*************************************

Un test qui passe toujours ne sert à rien. Nous avons donc introduit des erreurs volontaires dans le
code Python, une par une, puis relancé les tests.

.. list-table::
   :header-rows: 1
   :widths: 50 25 25

   * - Erreur introduite
     - Tests du cours
     - Notre test
   * - Direct : décalage du stylo oublié
     - Détectée
     - Détectée
   * - Direct : mauvaise solution choisie pour A3
     - Détectée
     - Détectée
   * - Inverse : mauvaise solution choisie pour A4
     - Détectée
     - **Non détectée**
   * - Inverse : erreur de signe sur l'angle :math:`\beta`
     - Détectée
     - **Non détectée**
   * - Cas impossibles non gérés
     - Détectée
     - Détectée

Chaque erreur est détectée par au moins une série de tests. Notre test ne voit pas celles du modèle
inverse, ce qui est normal : il ne vérifie que le modèle direct.

Nous avons aussi remplacé ``l1=0.080`` par ``l1=0.085`` dans notre test : **il passe toujours**. Les
deux méthodes reçoivent la même longueur fausse, donc elles restent d'accord.

*********************
Tests automatiques
*********************

Le fichier ``.github/workflows/ci.yml`` demande à GitHub de lancer les tests **à chaque push et à
chaque pull request**. GitHub :

1. démarre une machine neuve ;
2. installe ROS 2 et MuJoCo, puis compile le projet ;
3. lance les tests C++ et Python avec ``colcon test`` ;
4. affiche le résultat, vert ou rouge, sur la pull request.

Un nouveau fichier de test doit être déclaré dans ``CMakeLists.txt``, sinon GitHub ne le lance pas :

.. code-block:: cmake

   ament_add_pytest_test(test_methode_algebrique_py test/test_methode_algebrique.py)

**********
Limites
**********

- **Rien n'a été vérifié sur le robot réel.** Les jeux, les frottements et le comportement réel des
  moteurs ne sont pas testés.
- **Les longueurs sont supposées justes.** La simulation et nos modèles utilisent la même géométrie.
  Seule la comparaison à la CAO, avec une tolérance de 1 mm, peut révéler une longueur fausse.
- **Les limites des moteurs ne sont testées qu'en C++.** La version Python ne les vérifie pas.
- **Les trajectoires ne sont pas testées.** Nous vérifions des points isolés, pas un dessin complet.