.. _c03_gtest_ex04:

#####################################
Exercice 4 — Casser une tolérance
#####################################


**Énoncé**
   Remplacez ``kPosTol`` par ``2e-3`` (2 mm) et relancez le test précédent. Que se passe-t-il ?
   Quelle leçon en tirez-vous sur le choix d'une tolérance ?

**Réponse**

On garde le MGD faux de l':ref:`exercice 3 <c03_gtest_ex03>` (stylo en ``A3``) et on passe la
tolérance de 0,1 mm à 2 mm.

À première vue, rien ne change : 3 tests échouent et 1 passe, comme avant. Mais dans le détail,
**5 vérifications qui échouaient passent maintenant**, malgré le bug :

.. list-table::
   :header-rows: 1
   :widths: 50 16 17 17

   * - Vérification
     - Écart
     - À 0,1 mm
     - À 2 mm
   * - ``HomeConfiguration``, en y
     - 1,00 mm
     - Échoue
     - **Passe**
   * - ``MatchesMujocoSimulation``, en y, q1 = 90°, q4 = 80°
     - 1,53 mm
     - Échoue
     - **Passe**
   * - ``MatchesMujocoSimulation``, en y, q1 = 110°, q4 = 80°
     - 0,23 mm
     - Échoue
     - **Passe**
   * - ``MatchesMujocoSimulation``, en y, q1 = 130°, q4 = 80°
     - 1,01 mm
     - Échoue
     - **Passe**
   * - ``MatchesMujocoSimulation``, en y, q1 = 150°, q4 = 80°
     - 1,02 mm
     - Échoue
     - **Passe**
   * - **Total des vérifications en échec**
     -
     - **35**
     - **30**

``HomeConfiguration`` échoue toujours, car son écart en x (26,38 mm) dépasse largement 2 mm : il
suffit d'une vérification en échec pour qu'un test échoue.

Les 3 tests ne détectent encore le bug que parce que leurs autres écarts dépassent 2 mm,
jusqu'à 26,4 mm. Un bug de moins de 2 mm passerait inaperçu partout.

**La leçon** : une tolérance fixe la taille du plus petit bug que le test peut voir. Il faut la
choisir aussi serrée que possible, juste au-dessus de l'écart normal entre le code et la
référence. Ici, le MGD est un calcul exact et seule la convergence de la simulation crée un
écart : 0,1 mm suffit. L'élargir pour faire passer un test revient à masquer un bug.


Intérêt de la question
======================

Comprendre qu'un test peut perdre sa sensibilité sans que le bilan final le montre : il faut
comparer le détail des sorties, pas seulement le nombre de tests en échec.

*********
Preuves
*********

Dans le conteneur Docker, on recompile avec ``kPosTol = 2e-3``, puis on relance les 4 tests
``ForwardKinematics`` :

.. literalinclude:: preuves/ex04_sortie_kPosTol_2mm.txt
   :language: text
   :caption: Sortie complète de la compilation et de ``test_kinematics_cpp --gtest_filter='ForwardKinematics.*'``, à 2 mm

La sortie à 0,1 mm, qui sert de comparaison, est celle de
l':ref:`exercice 3 <c03_gtest_ex03>`.

Code
====

La seule modification par rapport à l'exercice 3 :

.. literalinclude:: preuves/ex04_diff_kPosTol.diff
   :language: diff
   :caption: test/test_kinematics.cpp

Le commentaire indique toujours « 0.1 mm » alors que la valeur est de 2 mm : il faut le mettre à
jour en même temps que la constante.

***********
À retenir
***********

- Une tolérance est la **résolution** du test : tout bug plus petit est invisible.
- La choisir à partir de l'écart normal attendu, pas pour faire passer un test.
- Un bilan identique (« 3 tests en échec ») ne veut pas dire que rien n'a changé.
