.. _c03_gtest_ex05:

#################################
Exercice 5 — Ajouter un test
#################################


**Énoncé**
   Les tests actuels ne vérifient pas les **limites articulaires** (``q1 ∈ [30°, 170°]``,
   ``q4 ∈ [10°, 150°]``, voir ``geometry.yaml``). Écrivez un test de la suite
   ``InverseKinematics`` qui vérifie qu'un point n'est accepté que si les angles renvoyés sont
   dans ces débattements. Faut-il modifier la spécification des fonctions ? Pourquoi ce choix
   n'est-il pas anodin ?

**Réponse**

Le test ajouté, ``InverseKinematics.AcceptedPointsRespectJointLimits``, vérifie quatre choses :

#. **Les limites de référence sont les bonnes** : celles du modèle MuJoCo correspondent à
   celles de ``geometry.yaml``.
#. **Un point hors limites est refusé** : (150 mm ; 120 mm) est atteignable géométriquement, mais
   demande q4 ≈ −31°.
#. **La zone de dessin reste accessible** : ses 12 cibles sont acceptées. Un MGI qui refuserait
   tout ne passerait donc pas.
#. **La règle est vraie partout** : sur 6 161 points espacés de 5 mm, un point est accepté si, et
   seulement si, une solution existe et respecte les limites.

**Faut-il modifier la spécification ? Oui.** Elle dit que le MGI renvoie ``nullopt`` « si le point
n'est pas atteignable », au sens géométrique. Le nouveau test demande de refuser des points
géométriquement atteignables : il contredit donc la spécification actuelle.

Plutôt que de changer le sens de la fonction existante, on ajoute une seconde version qui reçoit
les limites en paramètre : ``inverseKinematics(p, geometry, limits)``. La première ne change pas,
et les 10 tests livrés restent valables.

**Ce choix n'est pas anodin**, parce que :

- ``nullopt`` a maintenant deux sens, « hors d'atteinte » ou « hors limites », et l'appelant ne
  peut pas les distinguer ;
- le modèle géométrique dépend désormais des servos : en changer peut changer le résultat ;
- sans cette vérification, le servo bloque la consigne à sa limite sans prévenir, et le stylo
  s'arrête ailleurs que sur la cible.

**Amélioration possible** : ce test est long, car il vérifie quatre choses à la fois. On pourrait le
découper en quatre tests, un par vérification. En cas d'échec, le nom du test indiquerait
directement la cause, et une vérification en échec n'empêcherait plus les suivantes de s'exécuter.


Intérêt de la question
======================

Un nouveau test peut révéler que la spécification est incomplète. Il faut alors la faire évoluer
de façon visible, avant d'écrire le code.

*********
Preuves
*********

Dans le conteneur Docker, avec le MGD et le MGI implémentés et le nouveau test, les 11 tests
passent :

.. code-block:: bash

   ./build/five_bars_kinematics/test_kinematics_cpp

.. literalinclude:: preuves/ex05_sortie_test_kinematics_cpp.txt
   :language: text
   :caption: Sortie complète de ``test_kinematics_cpp``

Code
====

La spécification ajoutée :

.. code-block:: cpp
   :caption: include/five_bars_kinematics/kinematics.hpp

   /// Modèle géométrique inverse AVEC débattements (exercice 5 de p03s02) :
   /// comme la version géométrique, mais renvoie aussi std::nullopt si la solution du mode
   /// d'assemblage du robot sort des débattements. L'autre mode d'assemblage n'est pas cherché.
   std::optional<JointAngles> inverseKinematics(
     const PenPosition & p, const Geometry & geometry, const JointLimits & limits);

Son implémentation, qui réutilise la version géométrique :

.. code-block:: cpp
   :caption: src/kinematics.cpp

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

Le test ajouté :

.. literalinclude:: preuves/ex05_test_limites_articulaires.cpp
   :language: cpp
   :caption: test/test_kinematics.cpp

Toutes les modifications, avec le MGD et le MGI complets :
:download:`ex05_modifications.diff <preuves/ex05_modifications.diff>`.

***********
À retenir
***********

- Un test qui exige un comportement nouveau oblige à revoir la **spécification** avant le code.
- Ajouter une nouvelle fonction se voit ; changer le sens d'une fonction existante ne se voit pas.
- Tester aussi ce qui doit être **accepté** : sinon, un code qui refuse tout passerait.
