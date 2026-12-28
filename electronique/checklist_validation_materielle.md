# Checklist de validation matérielle — EdgeGuard AI

## 1. Vérification sous Wokwi (analyseur logique)

- [ ] Ouvrir `diagram.json` dans VS Code avec l'extension Wokwi.
- [ ] Vérifier le firmware compilé (`.pio/build/wokwi/firmware.bin` et `firmware.elf`).
- [ ] Identifier les trois premières voies de commande : `D0` (`ENA`, GPIO 25), `D1` (`IN1`, GPIO 26), `D2` (`IN2`, GPIO 27).
- [ ] Lancer une marche avant et observer les signaux PWM sur `ENA` (`D0`) et `ENB` (`D3`).
- [ ] Basculer l'interrupteur d'autorisation (`GPIO 13`) pour couper l'autorisation moteur.
- [ ] Vérifier que `ENA` et `ENB` reviennent à zéro après coupure.
- [ ] Joindre une capture légendée (base de temps et noms des voies visibles) et conserver la trace `edgeguard-signaux.vcd`.

## 2. Vérifications électriques avant montage réel

- [ ] **Adaptation de niveau `ECHO` (HC-SR04)** : vérifier si le capteur sort du `5 V` ; si oui, ajouter un pont diviseur ou un adaptateur de niveau vers `3,3 V` avant `GPIO 16` de l'ESP32.
- [ ] **Alimentations séparées / filtrées** : ne pas alimenter les moteurs DC depuis la broche `3V3` ou `VIN` de l'ESP32.
- [ ] **Masse commune** : relier les masses de la batterie moteur, du module L298N et de l'ESP32.
- [ ] **Protection** : prévoir fusible adapté et vérification de la polarité avant première mise sous tension.
- [ ] **OLED SSD1306** : confirmer la compatibilité `3,3 V` et l'adresse I²C `0x3C`.

## 3. Budget énergétique et coût

- [ ] Remplir [budget_energetique_bom.csv](budget_energetique_bom.csv) avec les références exactes, les courants mesurés et les prix unitaires datés.
- [ ] Calculer `P = U × I` par branche et additionner les puissances en watts (`W`).
- [ ] Estimer l'autonomie (`Wh utiles / W moyens`) en ne comptant les pertes qu'une seule fois.
