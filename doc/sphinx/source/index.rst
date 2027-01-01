####################################
Mécanisme 5 barres : tests et doc
####################################

Ce projet porte sur un robot de dessin à deux moteurs, le **mécanisme 5 barres**
(ou pantographe). Nous avons écrit ses modèles géométriques, en C++ et en Python, en suivant
un développement guidé par les tests.

.. figure:: images/schema_cinematique.svg
   :width: 70%
   :align: center
   :alt: Schéma cinématique du mécanisme 5 barres, avec les points A1 à A5

   Schéma cinématique du mécanisme (source : cours de M. Yguel).

*****************
Le mécanisme
*****************

Les moteurs sont en **A1** et **A5**. Les articulations A2, A3 et A4 sont libres. Le stylo est
fixé sur l'avant-bras gauche, avec un décalage par rapport à A3.

.. list-table::
   :header-rows: 1
   :widths: 15 55 30

   * - Nom
     - Description
     - Valeur
   * - l0
     - A1A5, distance entre les moteurs
     - 137,98 mm
   * - l1
     - A1A2, bras gauche
     - 80 mm
   * - l2
     - A2A3, avant-bras gauche
     - 157 mm
   * - l3
     - A3A4, avant-bras droit
     - 147 mm
   * - l4
     - A4A5, bras droit
     - 79 mm
   * - pen_dx
     - Décalage du stylo le long de A2A3
     - -16 mm
   * - pen_dy
     - Décalage du stylo sur le côté gauche de A2A3
     - 21 mm

*****************
Ce qu'on calcule
*****************

- **Modèle direct** : à partir des angles des moteurs (q1, q4), trouver la position (x, y)
  du stylo.
- **Modèle inverse** : à partir de la position (x, y) voulue, trouver les angles (q1, q4).

*****************************
Comment on vérifie le code
*****************************

- Les tests comparent nos calculs à une **simulation MuJoCo** du robot.
- Un test supplémentaire compare le modèle direct à une **seconde méthode de calcul**.
- GitHub relance les tests à chaque *pull request*.
- Cette documentation est publiée automatiquement à chaque modification de la branche
  ``rolling``.

.. toctree::
   :maxdepth: 2
   :caption: Sommaire

   c03_gtest_reponses/index
   Equations_geometriques/index
   Tests/index
   Visualisation_5_barres/index