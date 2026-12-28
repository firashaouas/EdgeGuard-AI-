# EdgeGuard AI — Module Mécanique

Documentation et supports de travail pour la partie mécanique (S5 · Critères 1, 4 et 9 · Châssis, mobilité et support caméra), préparés par **Mariem Baghdadi**.

![Vue de dessus cotée du modèle de châssis](vue_dessus_chassis.svg)

*Vue de dessus du modèle PyBullet, cotes en mm. Ce sont les dimensions de la simulation, pas des cotes de fabrication.*

## Contenu du dossier

| Fichier | Description |
|---|---|
| [mecanique.md](mecanique.md) | Document principal : géométrie, implantation, rotation de la caméra et validation |
| [vue_dessus_chassis.svg](vue_dessus_chassis.svg) | Vue de dessus cotée du modèle simulé |
| [dimensions_chassis.csv](dimensions_chassis.csv) | Position et taille de chaque élément du modèle, avec une colonne pour les mesures réelles |
| [bilan_masses.csv](bilan_masses.csv) | Modèle de bilan des masses à compléter pour situer le centre de masse |
| [calculs_mecaniques.py](calculs_mecaniques.py) | Calcul de l'encombrement et des vitesses de roue à partir de `edgeguard_3d.py` |
| [checklist_validation_mecanique.md](checklist_validation_mecanique.md) | Contrôles en simulation, puis sur le prototype |

## Lancer les calculs

Depuis la racine du dépôt, sans dépendance à installer :

```bash
python mecanique/calculs_mecaniques.py
python mecanique/calculs_mecaniques.py --allee 90
```

L'option `--allee` donne la largeur de l'allée en cm (80 par défaut).

## Points à retenir pour le prototype

- **Vitesse en pivot.** La simulation envoie 100 % aux moteurs en marche avant (0,42 m/s) comme en pivot (1,6 rad/s, soit 0,32 m/s à la roue). Des moteurs réels réglés pour 0,42 m/s à 100 % pivoteraient donc plus vite que le modèle, à environ 2,1 rad/s. La consigne de pivot devra être étalonnée.
- **Position de la caméra.** Le boîtier dessiné est centré à 19 cm devant le centre du robot, alors que l'image virtuelle est prise à 25 cm et 13 cm plus haut. La hauteur du support réel reste à choisir.
- **Appuis.** Les quatre roues du modèle sont décoratives. Le prototype envisagé a deux roues motrices et un appui libre.

## Références du dépôt

- [edgeguard_3d.py](../edgeguard_3d.py) — `build_robot_details`, `front_distance`, `travel_clearance`, `patrol_command` et `render`
- [firmware/control.h](../firmware/control.h) — arrêt des roues à 24 cm ou moins
