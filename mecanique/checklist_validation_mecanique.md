# Checklist de validation mécanique — EdgeGuard AI

## 1. Vérification en simulation

- [ ] Lancer `python mecanique/calculs_mecaniques.py` et vérifier que la marge autour des roues est positive.
- [ ] Lancer `python edgeguard_3d.py --stock-at 0`, puis appuyer sur **V** pour suivre le robot.
- [ ] Capturer un virage près d'un obstacle. Repérer l'avant du robot et le sens du pivot.
- [ ] Vérifier que le robot s'arrête ou pivote quand la distance frontale atteint 60 cm.
- [ ] En caméra virtuelle, activer le balayage et chronométrer trois cycles (18 s attendues).
- [ ] Désactiver le balayage et vérifier que la caméra revient au centre.

## 2. Châssis du prototype

- [ ] Relever les dimensions réelles dans [dimensions_chassis.csv](dimensions_chassis.csv).
- [ ] Mesurer la distance entre le centre de pivot et le point le plus éloigné du robot. Si elle dépasse 34 cm, adapter `ROBOT_CLEARANCE`.
- [ ] Vérifier que rien ne masque le HC-SR04, câbles compris.
- [ ] Vérifier que les roues tournent sans frotter sur le châssis.

## 3. Masse et stabilité

- [ ] Peser chaque composant et remplir [bilan_masses.csv](bilan_masses.csv).
- [ ] Calculer le centre de masse : `x = Σ(m·x) / Σm`, puis de même pour `y` et `z`.
- [ ] Vérifier que sa projection au sol tombe dans le triangle formé par les deux roues motrices et l'appui libre.
- [ ] Tester un freinage et un pivot à vitesse réduite avant la vitesse de patrouille.

## 4. Support de caméra

- [ ] Déplacer la caméra à la main de −45° à +45°, hors tension. La nappe CSI ne doit ni se tendre ni se coincer.
- [ ] Vérifier que la caméra ne masque pas le HC-SR04 aux deux extrémités.
- [ ] Choisir le servomoteur selon la masse du support et la vitesse de balayage affichée par le script.

## 5. Mobilité

- [ ] Mesurer la vitesse en ligne droite sur 2 m et la comparer à 0,42 m/s.
- [ ] Chronométrer un tour complet sur place et le comparer à la durée affichée par le script.
- [ ] Étalonner séparément les commandes de marche avant et de pivot.
