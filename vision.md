# EdgeGuard AI | Détection de feu et de fumée

**S5 · Critères 3, 5 et 6 · Évaluation du modèle**

Le robot doit reconnaître un départ de feu sans s'immobiliser à chaque fausse détection. Un mouvement du visage devant la webcam a notamment produit un cadre fugitif. La simulation combine désormais un seuil de confiance par image et une confirmation dans le temps. Le gain sur les faux positifs reste à quantifier.

## De l'image à l'alerte

```mermaid
flowchart TD
    A[Caméra PyBullet] --> C[Prétraitement]
    B[Webcam du PC] --> C
    C --> D[YOLOv8n via ONNX Runtime]
    D --> E[Seuil de 55 % et suppression des doublons]
    E --> F{Même classe et même zone pendant 0,5 s ?}
    F -->|Oui| G[Cadre, arrêt et alerte locale]
    F -->|Non| H[Attendre une nouvelle image]
    G --> I[Publication MQTT si configurée]
```

*Figure 1. Une seule source fournit les images à la fois. La touche C change la source et réinitialise le suivi.*

Le prétraitement conserve les proportions, complète l'image à 640 × 640 pixels et normalise les valeurs par division par 255. Le modèle produit des boîtes et des scores pour les classes `fire` et `smoke`. La suppression non maximale (NMS) réduit les boîtes redondantes sur une image.

Entre deux images successives, le suivi exige la même classe et un recouvrement IoU d'au moins 0,20. L'IoU est le rapport entre l'aire commune des deux boîtes et leur aire totale réunie. Une image sans correspondance interrompt la piste. Le seuil de 55 % est un paramètre de décision. Il ne mesure pas la précision du modèle.

## Performances préliminaires sur PC

| Indicateur | CPU | GPU RTX 4060 | Interprétation |
|---|---:|---:|---|
| Images retenues | 9 | 30 | Essais de tailles différentes |
| Inférence moyenne | 126,3 ms | 25,6 ms | Appel ONNX Runtime seul |
| P95 de l'inférence | 180,6 ms | 32,0 ms | 95 % des durées sont sous ce seuil environ |
| Détection moyenne | 136,7 ms | 34,6 ms | Prétraitement, modèle et post-traitement |
| Débit de la boucle | 1,1 FPS | 1,1 FPS | Inclut le rendu de la simulation |

Le modèle ONNX occupe 12,27 Mo. Les essais exploratoires satisfont les cibles proposées de 150 ms sur CPU et 50 ms sur GPU en moyenne. Le débit reste sous la cible proposée de 10 FPS. À 1,1 FPS, deux images arrivent en moyenne à 0,91 s d'intervalle. Une confirmation réglée à 0,5 s peut donc prendre davantage de temps. Ces mesures ne couvrent ni le transport MQTT ni le délai physique de freinage.

## Vérification reproductible

Depuis la racine, avec les dépendances installées et CUDA disponible pour le deuxième essai, exécuter séparément les deux commandes.

```bash
python edgeguard_3d.py --device cpu --frames 33 --stock-at 0
python edgeguard_3d.py --device cuda --frames 33 --stock-at 0
```

La boucle ignore les trois premières images pour les statistiques de détection et garde les 30 dernières. Refaire trois fois chaque essai dans les mêmes conditions. Joindre les sorties du terminal, le matériel utilisé et la date. Tester ensuite la webcam avec une vidéo de flammes et une scène sans feu. Relever les alertes injustifiées et les incidents manqués.

**Limites.** La précision, le rappel et la mAP exigent des annotations de référence et un jeu de test indépendant. La provenance des données et les résultats d'entraînement restent à documenter. Le prototype Raspberry Pi utilise encore 45 % par défaut et ne reprend pas le filtre temporel de la simulation.

**Références du dépôt** · `edgeguard_3d.py` (FireDetector, PersistentDetections), `yolo/surveillance_feu_fumee.py`, `yolo/best.onnx`, `edgeguard_pi.py`.
