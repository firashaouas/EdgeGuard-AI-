# EdgeGuard AI

**Robot de surveillance industrielle · ESPRIT · 4IA2**

EdgeGuard simule une patrouille nocturne dans un entrepôt. Le robot contourne les obstacles et analyse les images de sa caméra avec YOLOv8n. Lorsqu'il confirme la présence de feu ou de fumée, il s'arrête et publie une alerte si MQTT est activé.

[Installation](#installation) · [Commandes](#commandes) · [Wokwi et MQTT](#wokwi-et-mqtt) · [Architecture](#architecture) · [Tests](#tests) · [Structure du dépôt](#structure-du-dépôt)

![Patrouille EdgeGuard avec vue générale de l’entrepôt à gauche, caméra embarquée à droite et mesures de latence en bas](docs/edgeguard-3d.png)

*Capture de la simulation sur CPU, en mode autonome. La zone inférieure affiche la distance frontale, les détections confirmées et les performances de la boucle.*

## Installation

La première démonstration fonctionne sur PC sans carte ESP32, webcam, GPU ni broker MQTT. Le modèle [best.onnx](yolo/best.onnx) est inclus dans le dépôt. Les commandes ci-dessous utilisent **Python 3.12** et s'exécutent à la racine du dépôt.

### 1. Cloner et créer un environnement virtuel

```bash
git clone https://github.com/firashaouas/EdgeGuard-AI-.git
cd EdgeGuard-AI-
python -m venv .venv
```

Activer l'environnement dans chaque nouveau terminal.

| Terminal | Commande |
|---|---|
| PowerShell sous Windows | `.\.venv\Scripts\Activate.ps1` |
| Git Bash sous Windows | `source .venv/Scripts/activate` |
| Linux ou macOS | `source .venv/bin/activate` |

### 2. Choisir un moteur d'inférence

Choisir **une seule** des deux installations dans un environnement neuf. Les deux distributions ONNX Runtime fournissent le même module Python.

**CPU · démarrage conseillé**

```bash
python -m pip install -r requirements-robot.txt -r yolo/requirements.txt pygame pybullet
```

**GPU NVIDIA · pilote compatible CUDA requis**

```bash
python -m pip install -r requirements-robot.txt pygame pybullet "numpy>=1.24" "opencv-python>=4.8" "onnxruntime-gpu[cuda,cudnn]>=1.16"
```

Sur le PC Windows utilisé pour la capture, le module `pybullet` est fourni par `pybullet-arm64==3.2.8`. Si la distribution standard ne se compile pas, utiliser une distribution compatible avec la plateforme et la version de Python installées.

### 3. Lancer la première patrouille

```bash
python edgeguard_3d.py --device cpu --stock-at 0
```

La fenêtre affiche l'usine à gauche et la caméra à droite. Le robot démarre en mode nuit. Appuyer sur **V** pour le suivre, puis sur **G** pour déclencher un incident au rayon. L'option `--stock-at 0` laisse le choix du moment à l'opérateur. Sans cette option, le scénario démarre après 1,25 seconde de patrouille simulée avec la caméra virtuelle.

## Commandes

| Usage | Commande |
|---|---|
| Démarrage automatique du scénario | `python edgeguard_3d.py` |
| Patrouille sur GPU sans incident automatique | `python edgeguard_3d.py --device cuda --stock-at 0` |
| Webcam par défaut | `python edgeguard_3d.py --webcam` |
| Deuxième caméra du PC | `python edgeguard_3d.py --webcam 1` |
| Prédiction sur une image locale | `python edgeguard_3d.py --image photo.jpg` |
| Liste complète des options | `python edgeguard_3d.py --help` |

Par défaut, `--device auto` privilégie CUDA lorsqu'il est disponible. Le terminal indique le moteur réellement sélectionné. Le mode `--image` retourne les prédictions d'une image unique, sans confirmation temporelle.

| Touche ou bouton | Action |
|---|---|
| **C** | Basculer entre caméra virtuelle et webcam. Une seule source alimente YOLO à la fois. |
| **Balayer la caméra** | Balayer de −45° à +45° en caméra virtuelle, avec un cycle de 6 s. |
| **V** | Alterner entre vue générale et suivi du robot. |
| **G** | Déclencher ou retirer l'incident du rayon. |
| **F** / **S** | Afficher ou retirer respectivement le feu ou la fumée dans la scène 3D. |
| **M** | Basculer entre pilotage manuel et automatique. |
| **Z** / **Q** / **D** | Avancer, pivoter à gauche ou à droite en mode manuel. |
| **Espace** | Quitter le mode automatique. Relâcher les touches de direction pour s'arrêter. |
| **R** / **Entrée** | Acquitter une alerte et autoriser la reprise. |
| **Échap** | Fermer la simulation. |

## Wokwi et MQTT

Les deux intégrations sont indépendantes. **RFC2217** transporte les commandes et les réponses de l'ESP32 sur le port **4000**. **MQTT** publie les événements vers le broker local sur le port **1883**.

### Préparation

Installer VS Code et son extension Wokwi. Ouvrir le dossier contenant [platformio.ini](platformio.ini) et [wokwi.toml](wokwi.toml).

```bash
python -m pip install platformio amqtt
python -m platformio run -e wokwi
```

La compilation génère `.pio/build/wokwi/firmware.bin` et `firmware.elf`. La relancer après une modification du firmware ou si les fichiers manquent.

### Démarrage de la démonstration complète

**1. Terminal A** — démarrer le broker et laisser le terminal ouvert.

```bash
python -m amqtt.scripts.broker_script -c mqtt-broker.yml
```

**2. VS Code** — appuyer sur **F1**, sélectionner **Wokwi: Start Simulator** et vérifier l'interrupteur d'autorisation du montage.

**3. Terminal B** — lancer la simulation une fois Wokwi démarré.

```bash
python edgeguard_3d.py --esp rfc2217://127.0.0.1:4000 --mqtt-host 127.0.0.1 --night-after 3 --device auto --stock-at 0
```

Après trois secondes simulées, le robot peut quitter la base si l'ESP32 autorise le mouvement. Ajouter `--webcam` pour analyser directement la caméra du PC.

**4. Observation facultative** — si les clients Mosquitto sont installés, ouvrir un troisième terminal avant de déclencher l'incident.

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -t "edgeguard/sim/#" -v
```

| Topic | Données publiées |
|---|---|
| `edgeguard/sim/presence` | Connexion ou déconnexion, dernier état conservé |
| `edgeguard/sim/status` | Mode nuit, consignes gauche et droite, distance en cm et état |
| `edgeguard/sim/alert` | Classes détectées et scores de confiance |

Le [broker de démonstration](mqtt-broker.yml) écoute sur la boucle locale et autorise les connexions anonymes. Les alertes ne sont pas conservées pour les abonnés qui arrivent après l'événement.

## Architecture

```mermaid
flowchart TD
    A[Usine PyBullet] --> B[Caméra virtuelle]
    A --> C[Navigation et distances]
    B --> D[YOLOv8n avec ONNX Runtime]
    E[Webcam PC] --> D
    D --> F[Confirmation temporelle]
    F --> G[Décision de mouvement]
    C --> G
    G <-->|RFC2217 facultatif| H[ESP32 Wokwi]
    H <--> I[HC-SR04]
    H --> J[OLED et analyseur logique]
    G --> K[Mouvement dans PyBullet]
    G -->|MQTT facultatif| L[Broker local]
```

- **Vision.** Le prétraitement prépare une entrée de 640 × 640 pixels. La simulation filtre les scores à 55 % par défaut. Pour confirmer une détection, elle exige la même classe et un recouvrement des boîtes successives d'au moins 20 % pendant 0,5 s. Une image sans correspondance interrompt le suivi.
- **Navigation.** PyBullet anticipe les obstacles à 60 cm, examine les passages disponibles et choisit un pivot. Si la place manque, le robot reste à l'arrêt.
- **Commande embarquée.** Le firmware lit le HC-SR04 environ toutes les 65 ms. Il bloque les roues à 24 cm ou moins, si la mesure échoue ou après 300 ms sans trame valide. Dans Wokwi, l'analyseur logique observe les signaux de commande des moteurs.

## Tests

### Reproduire une mesure de latence

Exécuter les commandes séparément sur le même PC. La deuxième requiert l'installation GPU.

```bash
python edgeguard_3d.py --device cpu --stock-at 0 --frames 33 --output patrouille.png
python edgeguard_3d.py --device cuda --stock-at 0 --frames 33
```

Le mode `--frames` exécute la boucle sans fenêtre Pygame. Après trois images de préchauffage, les statistiques de détection portent sur les 30 dernières images. Le fichier PNG contient le dernier rendu.

| Indicateur | Interprétation |
|---|---|
| Inférence | Durée moyenne de l'appel ONNX Runtime `session.run()`, mesurée avec `perf_counter()`. |
| P95 | Durée en dessous de laquelle se situent environ 95 % des inférences mesurées. |
| Détection totale | Prétraitement, inférence et post-traitement. La confirmation temporelle et le transport MQTT sont exclus. |
| FPS | Débit de la boucle complète, incluant le rendu 3D. |

Un premier essai sur RTX 4060 a donné **25,6 ms d'inférence moyenne** et un **P95 de 32 ms** sur 30 images. La boucle complète atteignait 1,1 FPS pendant cet essai. Le délai réel de confirmation peut donc dépasser 0,5 s selon l'intervalle entre deux images.

### Parcours de vérification

| Essai | Manipulation | Observation attendue |
|---|---|---|
| Navigation | Lancer avec `--stock-at 0` et suivre le robot avec V. | Le robot pivote devant un obstacle ou s'immobilise si le passage est fermé. |
| Arrêt embarqué | En mode nuit connecté, régler le HC-SR04 Wokwi à 24 cm sur un passage libre. | État `NEAR` et deux commandes nulles. |
| Incident | En caméra virtuelle, appuyer sur G et observer les scores. | Si YOLO confirme une détection, le robot s'arrête et publie une alerte lorsque MQTT est connecté. |
| Reprise | Retirer l'incident puis appuyer sur R. | La patrouille reprend si les autres conditions l'autorisent. |

Le déclenchement d'un effet visuel ne force aucune prédiction. Les flammes synthétiques peuvent rester sans détection. En mode webcam, YOLO analyse la scène réelle filmée par le PC, même si un incendie apparaît dans la fenêtre 3D.

## Structure du dépôt

| Fichier ou dossier | Responsabilité |
|---|---|
| [edgeguard_3d.py](edgeguard_3d.py) | Scène PyBullet, navigation, interface Pygame, détection et mesures |
| [edgeguard_link.py](edgeguard_link.py) | Échanges série, surveillance du lien et publications MQTT |
| [yolo/](yolo/) | Modèle ONNX, prétraitement, post-traitement et outils de vision |
| [firmware/main.cpp](firmware/main.cpp) | Initialisation de l'ESP32, lecture des capteurs et commandes PWM |
| [firmware/control.h](firmware/control.h) · [oled.h](firmware/oled.h) | Priorités d'arrêt et affichage OLED |
| [diagram.json](diagram.json) · [wokwi.toml](wokwi.toml) | Composants, câblage virtuel et port série |
| [edgeguard_pi.py](edgeguard_pi.py) | Prototype Raspberry Pi 4 avec Picamera2 |
| [EdgeGuard_Pygame/](EdgeGuard_Pygame/) | Prototype 2D indépendant |

### Dépendances par fonction

- **Simulation 3D** — PyBullet pour la scène et Pygame pour l'interface.
- **Vision** — NumPy, OpenCV et ONNX Runtime. Le fichier [yolo/requirements.txt](yolo/requirements.txt) inclut aussi Twilio pour le script d'appel vocal séparé.
- **Communication** — pySerial et Paho MQTT dans [requirements-robot.txt](requirements-robot.txt). AMQTT sert de broker local.
- **Embarqué** — PlatformIO et le framework Arduino pour l'ESP32. Picamera2 est réservé au Raspberry Pi.

### Passage au robot physique

Le [guide Wokwi et Raspberry Pi](EDGEGUARD_WOKWI.md) détaille le brochage et le lancement sur Raspberry Pi OS. Le prototype Pi utilise la caméra CSI, un seuil de 45 % et une liaison série USB. Il gère la marche avant et l'arrêt. Le filtrage temporel, le choix autonome du virage et le balayage de la caméra restent propres à la simulation. Les performances du prototype physique restent à mesurer.

## Dépannage

| Symptôme | Vérification |
|---|---|
| Wokwi signale un firmware introuvable | À la racine du dépôt, exécuter `python -m platformio run -e wokwi` puis relancer Wokwi. |
| État `LINK` ou attente ESP32 | Vérifier que Wokwi tourne et que le port RFC2217 configuré est 4000. |
| État `OFF` | Vérifier l'interrupteur virtuel relié au GPIO 13. |
| CUDA indisponible | Relancer avec `--device cpu` et vérifier l'environnement Python utilisé. |
| Webcam indisponible | Fermer les applications qui utilisent la caméra et essayer `--webcam 1`. |
| Aucun message MQTT | Vérifier le broker, l'argument `--mqtt-host 127.0.0.1` et l'abonnement avant l'incident. |
