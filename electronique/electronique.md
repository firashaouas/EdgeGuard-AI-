# EdgeGuard AI | Câblage et alimentation

**S5 · Critères 1 et 9 · Implantation électronique**

Le montage Wokwi associe l'ESP32 à un télémètre, un écran et un interrupteur. Un analyseur logique enregistre huit signaux numériques. Le projet prévoit un étage de puissance L298N et deux moteurs pour le prototype. Le fichier de simulation ne modélise ni leur consommation ni leur couple.

## Schéma des signaux Wokwi

```mermaid
flowchart TD
    A[Interrupteur vers GND] -->|GPIO 13| B[ESP32]
    B -->|GPIO 17 TRIG| C[HC-SR04]
    C -->|GPIO 16 ECHO| B
    B -->|GPIO 21 et 22| D[OLED SSD1306]
    B -->|Six signaux de commande| E[Analyseur D0 à D5]
    C -.->|Observation TRIG et ECHO| F[Analyseur D6 et D7]
```

*Figure 1. Les deux blocs de mesure représentent le même analyseur. La table ci-dessous détaille les connexions du fichier diagram.json.*

| Fonction | GPIO ESP32 | Destination dans Wokwi |
|---|---|---|
| Vitesse et sens, côté gauche | 25, 26, 27 | D0 ENA, D1 IN1, D2 IN2 |
| Vitesse et sens, côté droit | 14, 32, 33 | D3 ENB, D4 IN3, D5 IN4 |
| Impulsion de distance | 17, repéré TX2 | TRIG et D6 |
| Retour de distance | 16, repéré RX2 | ECHO et D7 |
| Données et horloge I²C | 21 et 22 | SDA et SCL, adresse 0x3C |
| Autorisation moteur | 13 | Borne centrale de l'interrupteur, contact vers GND |
| Liaison série | TX0 et RX0 | Moniteur série, à 115 200 bauds |

Le schéma virtuel relie l'OLED à 3V3, le télémètre à VIN et les références de masse à GND. Ces connexions décrivent exclusivement Wokwi. Avant le montage réel, vérifier les tensions de chaque module, notamment le niveau ECHO admissible par l'ESP32, et faire valider l'adaptation des niveaux.

## Préparer le budget énergétique du prototype

| Sous-ensemble | Quantité prévue | Mesure ou information à obtenir |
|---|---:|---|
| Raspberry Pi 4 et caméra CSI | 1 ensemble | Puissance pendant l'inférence |
| ESP32, OLED, HC-SR04 | 1 ensemble | Puissance en surveillance |
| Carte de commande moteur | 1 | Pertes en charge et courant admissible |
| Moteurs DC | 2 | Courants de démarrage et de marche |
| Servomoteur de caméra | 1 envisagé | Pointe de courant et consommation en balayage |
| Batterie, conversion et protections | À définir | Énergie utile, rendement et limites de courant |

Calculer la puissance moyenne de chaque branche par le produit de sa tension et de son courant moyen. Pour plusieurs tensions, additionner les puissances en watts. L'autonomie estimée en heures correspond à l'énergie utile en Wh divisée par la puissance moyenne en W, avec les pertes comptées une seule fois. Chiffrer le coût en multipliant chaque quantité par son prix unitaire daté. Aucune autonomie ni aucun prix n'est validé sans références de composants.

## Contrôle à présenter

1. Ouvrir le montage Wokwi et identifier les trois premières voies de commande.
2. Pendant une marche avant, observer ENA et ENB. Couper ensuite l'autorisation sur GPIO 13.
3. Comparer les voies avant et après la coupure. Les commandes de vitesse doivent revenir à zéro.
4. Joindre une capture légendée indiquant la base de temps et les voies utilisées. Le fichier de trace configuré est `edgeguard-signaux.vcd`.

**Références du dépôt** · `diagram.json`, `firmware/main.cpp`, `wokwi.toml`.
