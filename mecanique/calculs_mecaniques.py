"""Encombrement et vitesses de roue du modèle EdgeGuard, lus dans edgeguard_3d.py."""
import argparse
import math
import re
from pathlib import Path

SIMULATEUR = Path(__file__).resolve().parent.parent / "edgeguard_3d.py"


def lire_modele(source):
    """Extrait les cotes (m) et les vitesses du code du simulateur."""
    # Les roues sont décrites dans cette seule méthode ; le reste de l'usine a ses propres boucles.
    robot = source.partition("def build_robot_details")[2].partition("\n    def ")[0]

    def nombres(motif, texte=source):
        trouve = re.search(motif, texte, re.MULTILINE)
        if trouve is None:
            raise SystemExit(f"Valeur introuvable dans {SIMULATEUR.name} : {motif}")
        return [float(valeur) for valeur in trouve.groups()]

    n = r"(-?\d*\.?\d+)"
    rayon, largeur = nombres(rf"GEOM_CYLINDER, radius={n}, length={n}", robot)
    y_droite, y_gauche = nombres(rf"for y in \({n}, {n}\):", robot)
    x_arriere, x_avant = nombres(rf"for x in \({n}, {n}\):", robot)
    return {
        "rayon_roue": rayon,
        "largeur_roue": largeur,
        "voie": y_gauche - y_droite,
        "empattement": x_avant - x_arriere,
        "degagement": nombres(rf"^ROBOT_CLEARANCE = {n}")[0],
        "vitesse": nombres(rf"^PATROL_SPEED = {n}")[0],
        "pivot": nombres(rf"^TURN_SPEED = {n}")[0],
        "angle_camera": nombres(rf"^CAMERA_SCAN_ANGLE = math\.radians\({n}\)")[0],
        "periode_camera": nombres(rf"^CAMERA_SCAN_PERIOD = {n}")[0],
    }


def calculer(m, allee):
    coin_x = m["empattement"] / 2 + m["rayon_roue"]
    coin_y = (m["voie"] + m["largeur_roue"]) / 2
    rayon_reel = math.hypot(coin_x, coin_y)
    vitesse_pivot = m["pivot"] * m["voie"] / 2
    tours = 60 / (math.tau * m["rayon_roue"])
    return [
        ("Largeur hors tout aux roues", 2 * coin_y * 100, "cm"),
        ("Rayon balayé par les roues en pivot", rayon_reel * 100, "cm"),
        ("Marge entre les roues et l'enveloppe", (m["degagement"] - rayon_reel) * 100, "cm"),
        ("Diamètre de l'enveloppe", 2 * m["degagement"] * 100, "cm"),
        (f"Marge de chaque côté, allée de {allee:g} cm", allee / 2 - m["degagement"] * 100, "cm"),
        ("Rotation des roues en marche avant", m["vitesse"] * tours, "tr/min"),
        ("Vitesse à la roue en pivot", vitesse_pivot, "m/s"),
        ("Rotation des roues en pivot", vitesse_pivot * tours, "tr/min"),
        ("Durée d'un tour complet sur place", math.tau / m["pivot"], "s"),
        ("Vitesse maximale de balayage caméra",
         m["angle_camera"] * math.tau / m["periode_camera"], "°/s"),
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--allee", type=float, default=80, help="largeur de l'allée en cm")
    args = parser.parse_args()
    modele = lire_modele(SIMULATEUR.read_text(encoding="utf-8"))
    for nom, valeur, unite in calculer(modele, args.allee):
        print(f"{nom:<42} {valeur:8.2f} {unite}")
    if args.allee / 100 < 2 * modele["degagement"]:
        print("Attention : l'enveloppe du robot ne passe pas dans cette allée.")


if __name__ == "__main__":
    main()
