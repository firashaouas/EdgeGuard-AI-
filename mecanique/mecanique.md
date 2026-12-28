# EdgeGuard AI | Châssis, mobilité et support caméra

**S5 · Critères 1, 4 et 9 · Étude de conception**

Dans une allée étroite, les coins du robot peuvent heurter un rayonnage pendant un virage même si la voie est libre devant le capteur. Le simulateur vérifie donc aussi l'espace occupé par le châssis. Le prototype devra reproduire cette capacité avec des mesures physiques.

## Géométrie du modèle PyBullet

| Paramètre | Valeur | Utilisation |
|---|---:|---|
| Rayon d'une roue visuelle | 10 cm | Diamètre de 20 cm |
| Largeur d'une roue | 5,5 cm | Encombrement latéral |
| Centres des roues sur l'axe longitudinal | ±13 cm | Écart avant-arrière de 26 cm |
| Centres sur l'axe transversal | ±20 cm | Voie de 40 cm |
| Avance de l'origine du capteur | 25 cm | Référence au centre du robot |
| Rayon de dégagement | 34 cm | Vérification géométrique du passage |
| Vitesse de patrouille demandée | 0,42 m/s | Consigne de la simulation |

Les flancs extérieurs des roues sont distants de 40 + 5,5 = **45,5 cm**. L'enveloppe circulaire utilisée pour les manœuvres a un diamètre de **68 cm**. Dans une allée rectiligne de 80 cm, cette enveloppe centrée laisse 6 cm de chaque côté. Cet exemple ignore l'erreur de localisation et les obstacles en hauteur.

## Implantation envisagée en vue de dessus

```mermaid
flowchart TD
    A[Avant · HC-SR04 dégagé] --- B[Caméra sur support pivotant]
    B --- C[Centre · batterie en partie basse]
    D[Roue et moteur gauches] --- C
    C --- E[Roue et moteur droits]
    C --- F[Plateau électronique · Pi et ESP32]
    F --- G[Arrière · appui libre à étudier]
```

*Figure 1. Implantation fonctionnelle du prototype à deux roues motrices. La figure ne fixe pas les cotes de fabrication.*

Le rendu PyBullet affiche quatre roues décoratives. Les consignes de déplacement se décomposent en deux côtés, gauche et droit. Le prototype à deux moteurs pourrait utiliser une roue libre pour son troisième appui. Il faudra relever les dimensions des pièces, peser les principaux composants et vérifier que la projection du centre de masse reste dans le triangle des appuis.

## Rotation de la caméra

Le bouton de balayage modifie l'orientation horizontale de la caméra virtuelle de −45° à +45°. Un cycle complet dure six secondes. La caméra revient au centre lorsque le balayage est désactivé. Cette rotation laisse le châssis dans sa direction de marche.

Pour le prototype, placer la caméra sur un axe vertical et conserver le Raspberry Pi sur le plateau fixe. Prévoir du jeu dans la nappe CSI. Vérifier aux deux extrémités que le câble ne se tend pas, ne se coince pas et ne masque pas le capteur. Le servomoteur et sa commande restent à dimensionner et à tester. La touche C sélectionne la webcam du PC sans la faire pivoter.

## Validation à réaliser

1. Lancer `python edgeguard_3d.py --stock-at 0`, puis appuyer sur V pour obtenir la vue de suivi.
2. Capturer un virage près d'un obstacle. Repérer sur la figure l'avant du robot et le sens du pivot.
3. Activer le balayage en caméra virtuelle et chronométrer trois cycles. La durée attendue est de 18 s, avec une incertitude liée au débit d'affichage.
4. Ajouter une vue cotée du futur châssis et préciser quelles dimensions proviennent des pièces physiques.

**Référence du dépôt** · `edgeguard_3d.py`, fonctions `build_robot_details`, `front_distance` et `patrol_command`.
