##########################
Visualisation du mécanisme à 5 barres
##########################

L'objectif de cette section est simplement de visualiser le mécanisme à 5 barres dans RVIZ, avec les angles des moteurs et la position du stylo calculés par nos modèles géométriques. Pour réaliser cela, nous allons simplement reprendre les fichiers présents dans le dossier mujoco afin de les expliquer.

*************
Fichier URDF
*************

Les fichiers utilisés
=====================

Le robot est décrit par deux fichiers du dossier ``five_bars_description`` :
 
- ``urdf/five_bars.urdf.xacro`` : la géométrie du robot (pièces et articulations) ;
- ``urdf/five_bars.ros2_control.xacro`` : le matériel vu par ros2_control (les deux moteurs).
 
Les différentes cotes sont elles définies dans le fichier
``config/geometry.yaml``, le même fichier que celui utilisé par MuJoCo et par les tests.

Le modèle cinématique
=====================

Le fichier commence par la définition d'une macro qui est capable de créer les bars à partir d'un fichier STL. Les liens qui seront créés par cette macro seront ensuite réutilisés pour créer les deux branches du robot. Le code est le suivant :

.. figure:: images/macro.png
   :width: 80%
   :align: center
   :alt: Macro de définition des bras

   Macro de définition des bras


Le lien de départ s'appelle ``base``. Son repère a son origine en A1, l'axe x vers A5
et l'axe z vers le haut. Deux branches en partent, une par moteur. On peut ensuite définir les articulations :


.. list-table::
   :header-rows: 1
   :widths: 30 30 30
 
   * - Articulation
     - Type
     - Relie
   * - joint_q1
     - moteur (revolute)
     - base → link1
   * - joint_A2
     - passive (continuous)
     - link1 → link2
   * - joint_q4
     - moteur (revolute)
     - base → link4
   * - joint_A4
     - passive (continuous)
     - link4 → link3


La lisaison réalisée en A3 est particulière puisqu'elle permet de relier les deux branches du robot 5 barres. Ainsi, la pivot est définie pour les deux côtés ce qui permettra de relier les deux branches via la fermeture géométrique. Le code de définitions des différentes articulations est le suivant :

.. figure:: images/def_liaison.png
   :width: 80%
   :align: center
   :alt: Définition des 3 types de liaisons dans le mécanisme à 5 barres

   Définition des 3 types de liaisons dans le mécanisme à 5 barres

Trois repères fixes complètent l'arbre :
 
- ``pen_tip`` : la pointe du stylo, fixée sur link2 ;
- ``A3_link2`` et ``A3_link3`` : le point A3 vu depuis chacune des deux branches.


La boucle fermée en A3
======================
 
Un fichier URDF ne sait décrire qu'un **arbre** : une pièce ne peut avoir qu'un seul parent.
Dans le 5 barres, link2 et link3 sont reliés en A3, ce qui forme une boucle. Le fichier
ouvre donc la boucle : link3 n'est pas rattaché à link2.
 
Pour que les deux branches se rejoignent quand même, le nœud ``five_bars_state_updater``
calcule les angles des articulations passives à partir de q1 et q4.

*************
Visualisation du résultat avec RVIZ
*************