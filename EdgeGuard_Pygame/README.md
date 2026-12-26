# EdgeGuard — Simulation Pygame 2D

Projet ESPRIT 4IA2 — prototype de simulation et tests.
Inspiré du cahier des charges EdgeGuard et des deux photos du châssis.

## Installer et lancer (Windows / PowerShell)

Prérequis : Python 3.10 à 3.12 recommandé.
Décompresser le ZIP, ouvrir le dossier dans VS Code ou PowerShell.

```powershell
py -m pip install -r requirements.txt
py edgeguard.py
```

Sur Linux/macOS, remplacer `py` par `python3`.

## Contrôles

| Commande | Action |
|---|---|
| M / flèches | Mode manuel / commande des moteurs |
| E | Arrêt d'urgence, puis second E pour désactiver |
| L | Simuler la perte de liaison série ; watchdog 300 ms simulés |
| K | Simuler la perte des informations capteurs |
| N | Simuler la perte du réseau de supervision puis sa restauration |
| Espace | Geler/reprendre la simulation |
| 1 à 6 | Sélectionner obstacle, fuite, feu, fumée, déchet, UNKNOWN |
| Clic gauche | Insérer une anomalie dans un espace libre |
| Clic droit | Supprimer une anomalie |
| A | Réarmer l'arrêt critique après suppression de l'anomalie |
| V | Afficher/masquer les rayons et le cône |
| R | Nouvelle mission (conserve l'historique SQLite) |
| Échap | Quitter |

## Scénario de démonstration

1. Laisser le robot en mode AUTO ; il détecte le carton et le contourne.
2. Placer une fuite dans une allée libre : zone interdite et incident lorsque visible.
3. Appuyer sur N, puis placer un feu devant le robot, dans le cône caméra.
4. Vérifier l'arrêt critique et l'incident local en attente.
5. Appuyer sur N : transmission fictive des événements en attente.
6. Supprimer le feu par clic droit puis appuyer sur A pour reprendre.
7. Appuyer sur L : arrêt après 300 ms de temps simulé ; réactiver L.
8. Tester K et E.

## Architecture et hypothèses

- `Simulation` : monde, géométrie, capteurs, vision, contrôleur réactif et protections.
- `main()` : rendu Pygame, clavier, souris et tableau de bord.
- `run_tests()` : tests déterministes sans fenêtre ni dépendance pygame.
- Échelle hypothétique 100 px/m, rayon de collision 25 cm, vitesse 0,48 m/s,
  portée ultrason 1,50 m, caméra 2,25 m et champ 90°, seuil d'arrêt 18 cm.
  Les dimensions et paramètres doivent être calibrés sur le vrai robot.
- Les trois ultrasons sont des rayons à -45°, 0°, +45°. Leurs mesures sont idéales.
- La caméra virtuelle reconnaît les objets visibles grâce à leur position et classe
  connues ; aucun CNN, image RGB issue d'une caméra réelle ni TFLite n'est chargé.
  Les scores affichés sont fictifs. La vérification géométrique locale de passage
  complète les rayons et ne représente pas une mesure matérielle.
- Navigation réactive sans SLAM, avec rotation sur place et empreinte circulaire.
  Elle ne garantit pas la couverture complète de l'usine.
- SQLite stocke les incidents de toutes les missions dans edgeguard_incidents.sqlite.
  Le champ delivered_demo représente un transport simulé, pas de vrai MQTT.
- La sécurité réelle, le bruit des capteurs, la dynamique des moteurs, le temps
  d'inférence et l'autonomie ne sont pas validés par cette simulation.

## Tests

```powershell
py edgeguard.py --test
```

Sept tests : intersection rayon/obstacle, watchdog, arrêt de sécurité, passage
bloqué, incident critique et file hors ligne, occlusion de la caméra, patrouille
de 180 secondes simulées. Le résultat n'est pas une certification du robot réel.

## Étapes suivantes

1. Mesurer le châssis, calibrer les capteurs, les vitesses et les distances de sécurité.
2. Remplacer la classification virtuelle par un adaptateur du modèle vision.
3. Remplacer `choose()` par un adaptateur du modèle de direction et conserver
   les sécurités indépendantes.
4. Ajouter scénarios, bruit capteurs et tests paramétrés sur plusieurs cartes.
5. Vérifier avec ESP32 et Raspberry Pi réels puis mesurer les objectifs du cahier des charges.
