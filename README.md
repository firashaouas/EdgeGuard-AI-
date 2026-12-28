# EdgeGuard · Wokwi, patrouille nocturne et Raspberry Pi 4

Après trois secondes simulées, le robot quitte son emplacement. Il parcourt l'allée et surveille le rayon nord. La fumée puis les flammes du carton apparaissent en cours de trajet. Le jour, l'ESP32 garde le robot à l'arrêt. Devant un obstacle, PyBullet vérifie les passages autour du robot, choisit une direction et fait pivoter le châssis sur place avant de reprendre la patrouille. Le robot reste à l'arrêt si aucun passage n'est assez large.

## Démo dans VS Code

Ouvre le dossier qui contient `edgeguard_3d.py`, `platformio.ini`, `diagram.json` et `wokwi.toml`. Les tâches EdgeGuard de VS Code donnent aussi accès à la compilation, au broker Python et à la patrouille.

```powershell
python -m pip install -r requirements-robot.txt platformio
python -m platformio run -e wokwi
```

Dans VS Code, lance **Wokwi: Start Simulator** via F1. Laisse l'onglet Wokwi visible pendant le test. Dans un terminal indépendant, si Mosquitto est installé, lance le broker local.

```powershell
mosquitto -c .\mosquitto-edgeguard.conf
```

Sur PC, tu peux aussi installer un broker Python avec `python -m pip install amqtt` et le lancer avec `python -m amqtt.scripts.broker_script -c mqtt-broker.yml`. Lance un seul broker sur le port 1883.

Lance ensuite la simulation. Le code Arduino reçoit les demandes de mouvement et renvoie les consignes des roues sur le port série virtuel. PyBullet exécute ces consignes. MQTT publie les états et alertes via le PC.

```powershell
python .\edgeguard_3d.py --esp rfc2217://127.0.0.1:4000 --mqtt-host 127.0.0.1
```

- En marche avant, le firmware utilise la plus courte distance entre le HC-SR04 Wokwi et la mesure envoyée par PyBullet. Pendant un pivot, PyBullet vérifie le dégagement du châssis et le HC-SR04 Wokwi conserve son rôle d'arrêt. Descends son curseur à 24 cm ou moins pour tester cet arrêt. Avec `--wokwi-sensor`, seul le curseur est transmis au firmware et PyBullet continue de vérifier les obstacles de la scène.
- Pour observer les virages sans déclencher automatiquement l'incident du rayon, ajoute `--stock-at 0` à la commande de lancement.
- `--night-after 5` règle l'attente initiale en secondes simulées. `G` déclenche ou retire le départ de feu du rayon.
- L'interrupteur de Wokwi commande l'autorisation moteur. L'OLED affiche le mode, la distance et les consignes. L'analyseur logique représente les six entrées du L298N. Les moteurs et le châssis sont représentés par PyBullet.
- Pour observer la télémétrie, lance `mosquitto_sub -h 127.0.0.1 -t "edgeguard/#" -v`. Les topics sont `edgeguard/sim/{presence,status,alert}` et `edgeguard/robot/{presence,status,alert}`. Les alertes MQTT ne sont pas stockées dans une file persistante.

## Correspondance avec le prototype

| Élément | Wokwi et PyBullet | Prototype |
|---|---|---|
| ESP32 | DevKit, firmware Arduino | ESP32 via USB vers le Pi |
| Écran OLED | SSD1306 I²C | Adresse `0x3c`, SDA 21, SCL 22 |
| Driver de roues | Signaux PWM et direction visibles sur l'analyseur | L298N, ENA 25, IN1 26, IN2 27, ENB 14, IN3 32, IN4 33 |
| Capteur frontal | HC-SR04 simulé ou distance géométrique PyBullet | TRIG 17, ECHO 16 via adaptation 3,3 V si ECHO sort en 5 V |
| Interrupteur | Sur l'entrée ENABLE, actif à l'état bas | Entrée GPIO 13, prévue pour un contact logique |
| Caméra | Caméra virtuelle, YOLO ONNX sur le PC | Camera Module CSI et YOLO ONNX sur le Raspberry Pi 4 |
| Châssis, batterie, motoréducteurs | Châssis et mouvement simulés | Plateau en bois, porte-accus et moteurs GA25-370 visibles sur les photos |

Le brochage ci-dessus est celui du nouveau firmware. Vérifie les connexions réellement présentes sur ton châssis avant flash ou branchement. Le contact logique GPIO 13 est distinct de la coupure physique d'alimentation. Pour le premier essai moteur réel, garde les roues hors sol.

## Raspberry Pi 4

Utilise Raspberry Pi OS 64 bits. Installe l'accès caméra CSI et OpenCV via apt, puis crée un environnement Python qui voit les paquets système. Copie le projet avec le dossier `yolo`, notamment `best.onnx` et `surveillance_feu_fumee.py`.

```bash
sudo apt install python3-picamera2 python3-opencv python3-venv mosquitto mosquitto-clients
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements-robot.txt onnxruntime
python edgeguard_pi.py --esp /dev/ttyUSB0
```

Vérifie le port réel, par exemple `/dev/serial/by-id/`. Programme l'ESP32 avec l'environnement PlatformIO `robot`. Ce firmware lit la distance sur le capteur connecté à la carte. La version `wokwi` accepte aussi une distance injectée par PyBullet.

Le programme Pi analyse la caméra et publie les alertes dès le lancement. Le mouvement exige `--arm`, un interrupteur activé et une heure locale comprise entre 20 h et 6 h par défaut. L'arrêt reste actif jusqu'à redémarrage du programme Pi après une détection. Le seuil de confiance est 45 %. L'ESP32 ramène les deux consignes à zéro sur alerte, mesure invalide ou obstacle proche, et après 300 ms sans trame valide.

Documentation officielle : [Wokwi et transfert série](https://docs.wokwi.com/vscode/project-config#serial-port-forwarding), [caméra Raspberry Pi](https://www.raspberrypi.com/documentation/accessories/camera-software.html), [capteur ultrason et adaptation de niveau](https://learn.adafruit.com/ultrasonic-sonar-distance-sensors/pinouts).
