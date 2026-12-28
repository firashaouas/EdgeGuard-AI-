# EdgeGuard AI — Module Électronique

Documentation et supports de travail pour la partie électronique (S5 · Critères 1 et 9 · Implantation électronique), préparés par **Karim Mlayah**.

## Contenu du dossier

| Fichier | Description |
|---|---|
| [electronique.md](electronique.md) | Document principal : câblage Wokwi, schéma des signaux, budget énergétique et procédure de contrôle |
| [pinout_esp32.csv](pinout_esp32.csv) | Table de brochage structurée de l'ESP32 (alignée sur `diagram.json` et `firmware/main.cpp`) |
| [budget_energetique_bom.csv](budget_energetique_bom.csv) | Modèle de budget énergétique et nomenclature (BOM) à compléter avec les mesures et prix réels |
| [checklist_validation_materielle.md](checklist_validation_materielle.md) | Liste de vérification Wokwi et sécurité avant passage au prototype réel |

## Références du dépôt

- [diagram.json](../diagram.json) — composants et connexions Wokwi
- [firmware/main.cpp](../firmware/main.cpp) — attribution des GPIO, PWM (`1000 Hz`, `8 bits`), I²C (`400 kHz`) et liaison série (`115 200 bauds`)
- [wokwi.toml](../wokwi.toml) — configuration du simulateur et trace logique `edgeguard-signaux.vcd`
