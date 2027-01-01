.. _modeles_geometriques:

##########################
Modèles géométriques
##########################

Cette page explique les calculs du projet :

- le **modèle direct** donne la position du stylo à partir des angles des moteurs ;
- le **modèle inverse** donne les angles des moteurs à partir de la position du stylo.

Ils sont écrits en C++ (``kinematics.cpp``) et en Python (``kinematics.py``), avec la même méthode.

*************
Notations
*************

Le repère a pour origine A1. L'axe x va de A1 vers A5 et l'axe y va vers le stylo.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Notation
     - Signification
   * - :math:`q_1`
     - Angle du bras gauche A1A2 par rapport à l'axe x (moteur en A1)
   * - :math:`q_4`
     - Angle du bras droit A5A4 par rapport à l'axe x (moteur en A5)
   * - :math:`l_0`
     - Distance A1A5 entre les moteurs : 137,98 mm
   * - :math:`l_1, l_2`
     - Bras gauche A1A2 : 80 mm. Avant-bras gauche A2A3 : 157 mm
   * - :math:`l_3, l_4`
     - Avant-bras droit A3A4 : 147 mm. Bras droit A4A5 : 79 mm
   * - :math:`p_x, p_y`
     - Décalage du stylo par rapport à A3 : -16 mm le long de A2A3, 21 mm sur sa gauche
       (``pen_dx`` et ``pen_dy`` dans le code)

.. note::

   Le code utilise des **mètres** et des **radians**. Les exemples de cette page sont en
   millimètres et en degrés, pour être plus lisibles.

********************************
L'outil : croiser deux cercles
********************************

Une articulation inconnue est toujours à une distance connue de deux points. Elle se trouve donc
au **croisement de deux cercles**.

On cherche les points communs au cercle de centre :math:`C_1` et de rayon :math:`r_1`, et au
cercle de centre :math:`C_2` et de rayon :math:`r_2`. On note :math:`d` la distance entre les
centres et :math:`\vec{e}` le vecteur unitaire qui va de :math:`C_1` vers :math:`C_2`.

.. math::

   a = \frac{r_1^2 - r_2^2 + d^2}{2d}
   \qquad
   h = \sqrt{r_1^2 - a^2}

- :math:`a` est la distance à parcourir depuis :math:`C_1` le long de :math:`\vec{e}` ;
- :math:`h` est l'écart à faire ensuite perpendiculairement.

Avec :math:`\vec{n} = (-e_y, e_x)`, la perpendiculaire à gauche de :math:`\vec{e}`, les deux
solutions sont :

.. math::

   M = C_1 + a\,\vec{e} \pm h\,\vec{n}

Le signe :math:`+` donne le point à gauche de :math:`C_1 C_2`, le signe :math:`-` celui de droite.

Les cercles ne se croisent pas si :math:`d > r_1 + r_2` (trop éloignés) ou si
:math:`d < |r_1 - r_2|` (l'un est dans l'autre). Le mécanisme ne peut alors pas se fermer, et la
fonction renvoie ``None``.

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/five_bars_kinematics/kinematics.py
   :language: python
   :pyobject: circle_intersection
   :caption: Croisement de deux cercles, dans kinematics.py

*****************
Modèle direct
*****************

**On connaît** :math:`q_1` et :math:`q_4`. **On cherche** la position :math:`P` du stylo.

.. figure:: ../images/intersection_cercles.svg
   :width: 90%
   :align: center
   :alt: A3 au croisement du cercle de centre A2 et du cercle de centre A4

   Le mécanisme à l'échelle pour q1 = 110° et q4 = 40°. A3 est au croisement des deux cercles.

Étape 1 : placer les bouts des bras
===================================

.. math::

   A_2 = \begin{pmatrix} l_1 \cos q_1 \\ l_1 \sin q_1 \end{pmatrix}
   \qquad
   A_4 = \begin{pmatrix} l_0 + l_4 \cos q_4 \\ l_4 \sin q_4 \end{pmatrix}

Étape 2 : trouver A3
====================

A3 est à la distance :math:`l_2` de A2 et :math:`l_3` de A4. On croise donc le cercle
:math:`(A_2, l_2)` et le cercle :math:`(A_4, l_3)`.

Il y a deux solutions. On garde celle qui est **à gauche** du vecteur
:math:`\overrightarrow{A_2 A_4}` : c'est l'assemblage du vrai robot, avec A3 loin des moteurs.

Étape 3 : ajouter le décalage du stylo
======================================

Le stylo est fixé sur l'avant-bras gauche. On note :math:`\vec{u}` la direction de A2 vers A3, et
:math:`\vec{v}` sa perpendiculaire à gauche :

.. math::

   \vec{u} = \frac{\overrightarrow{A_2 A_3}}{l_2}
   \qquad
   \vec{v} = \begin{pmatrix} -u_y \\ u_x \end{pmatrix}
   \qquad
   P = A_3 + p_x\,\vec{u} + p_y\,\vec{v}

Exemple chiffré
===============

Pour :math:`q_1 = 110°` et :math:`q_4 = 40°` :

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Grandeur
     - Valeur
   * - A2
     - (-27,36 ; 75,18) mm
   * - A4
     - (198,50 ; 50,78) mm
   * - :math:`d`, :math:`a`, :math:`h`
     - 227,17 mm, 120,28 mm, 100,91 mm
   * - A3
     - (103,06 ; 162,58) mm
   * - **Stylo P**
     - **(78,07 ; 171,12) mm**

*****************
Modèle inverse
*****************

**On connaît** la position :math:`P = (x, y)` du stylo. **On cherche** :math:`q_1` et :math:`q_4`.
On remonte du stylo vers les moteurs.

Étape 1 : le stylo vu depuis A2
===============================

Le stylo et l'avant-bras gauche forment une seule pièce rigide. La distance :math:`l_p` entre A2
et P est donc constante, tout comme l'angle :math:`\beta` entre A2A3 et A2P :

.. math::

   l_p = \sqrt{(l_2 + p_x)^2 + p_y^2} \approx 142{,}56 \text{ mm}
   \qquad
   \beta = \operatorname{atan2}(p_y,\; l_2 + p_x) \approx 8{,}47°

Étape 2 : trouver A2
====================

On croise le cercle :math:`(A_1, l_1)` et le cercle :math:`(P, l_p)`. On garde la solution **à
gauche** de :math:`\overrightarrow{A_1 P}` : le coude gauche plie vers la gauche.

Étape 3 : trouver A3
====================

La direction de A2A3 est celle de A2P, tournée de :math:`-\beta` :

.. math::

   \theta_2 = \operatorname{atan2}(y - y_{A_2},\; x - x_{A_2}) - \beta
   \qquad
   A_3 = A_2 + l_2 \begin{pmatrix} \cos\theta_2 \\ \sin\theta_2 \end{pmatrix}

Étape 4 : trouver A4
====================

On croise le cercle :math:`(A_5, l_4)` et le cercle :math:`(A_3, l_3)`. On garde la solution **à
droite** de :math:`\overrightarrow{A_5 A_3}` : le coude droit plie vers la droite.

Étape 5 : en déduire les angles
===============================

.. math::

   q_1 = \operatorname{atan2}(y_{A_2},\; x_{A_2})
   \qquad
   q_4 = \operatorname{atan2}(y_{A_4},\; x_{A_4} - l_0)

Si l'un des croisements n'existe pas, le point est inatteignable et la fonction renvoie ``None``.

**Vérification :** avec P = (78,07 ; 171,12) mm, on retrouve :math:`q_1 = 110°` et
:math:`q_4 = 40°`, les angles de l'exemple précédent.

*****************************************
Seconde méthode pour le modèle direct
*****************************************

Nous avons aussi trouvé A3 par un calcul algébrique, écrit au départ sous MATLAB. Il sert à
**vérifier** le modèle direct dans ``test_methode_algebrique.py``.

On note :math:`(a, b)` les coordonnées de :math:`\overrightarrow{A_2 A_4}` et :math:`\theta_3` la
direction de A4 vers A3. Ici, :math:`a` n'est pas la distance de la méthode des cercles. La
condition :math:`A_2 A_3 = l_2` s'écrit :

.. math::

   (a + l_3 \cos\theta_3)^2 + (b + l_3 \sin\theta_3)^2 = l_2^2

On développe, en posant :math:`k = l_2^2 - l_3^2 - a^2 - b^2` :

.. math::

   2 a l_3 \cos\theta_3 + 2 b l_3 \sin\theta_3 = k

Avec :math:`t = \tan(\theta_3 / 2)`, on a :math:`\cos\theta_3 = \frac{1 - t^2}{1 + t^2}` et
:math:`\sin\theta_3 = \frac{2t}{1 + t^2}`. On obtient une équation du second degré :

.. math::

   (k + 2 a l_3)\,t^2 - 4 b l_3\,t + (k - 2 a l_3) = 0

- Si le discriminant est négatif, le mécanisme ne peut pas se fermer.
- Sinon, la racine avec le signe :math:`+` devant la racine carrée du discriminant correspond à
  l'assemblage du robot.

On ajoute ensuite le décalage du stylo, comme à l'étape 3 du modèle direct.

.. note::

   :math:`\theta_3` va de A4 vers A3. L'angle :math:`q_3` du schéma du cours est dans l'autre
   sens : les deux diffèrent de 180°.

**********
Limites
**********

- Les modèles ne vérifient pas les débattements des moteurs. Seule une variante C++ du modèle
  inverse le fait (voir :ref:`c03_gtest_ex05`).
- Ils supposent des pièces rigides et sans jeu.
- Ils n'ont pas été essayés sur le robot réel.
