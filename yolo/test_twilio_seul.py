"""
Test uniquement l'appel Twilio (paquet twilio seul, pas OpenCV / YOLO).
Variables d'environnement :
  TWILIO_ACCOUNT_SID, TWILIO_AUTH_TOKEN, TWILIO_FROM, TWILIO_TO
Optionnel : TWILIO_ALERT_MESSAGE (texte lu à l'appel)

PowerShell (même session que le lancement) :
  $env:TWILIO_ACCOUNT_SID = "<YOUR_TWILIO_ACCOUNT_SID>"
  $env:TWILIO_AUTH_TOKEN = "<YOUR_TWILIO_AUTH_TOKEN>"
  $env:TWILIO_FROM = "<YOUR_TWILIO_FROM>"
  $env:TWILIO_TO = "<YOUR_TWILIO_TO>"

Puis :
  python test_twilio_seul.py
"""
from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

DEFAULT_MESSAGE = (
    "Test Twilio. Si vous entendez ce message, la configuration est correcte."
)


def _twiml_say_french(message: str) -> str:
    root = ET.Element("Response")
    say = ET.SubElement(root, "Say")
    say.set("language", "fr-FR")
    say.text = escape(message)
    return ET.tostring(root, encoding="unicode")


def main() -> None:
    required = (
        "TWILIO_ACCOUNT_SID",
        "TWILIO_AUTH_TOKEN",
        "TWILIO_FROM",
        "TWILIO_TO",
    )
    missing = [k for k in required if not os.environ.get(k)]
    if missing:
        print("Variables manquantes : " + ", ".join(missing), file=sys.stderr)
        print(
            "Définis-les dans PowerShell puis relance (voir en-tête de ce fichier).",
            file=sys.stderr,
        )
        raise SystemExit(1)

    try:
        from twilio.rest import Client
    except ImportError:
        print("Installe le paquet : pip install twilio", file=sys.stderr)
        raise SystemExit(1)

    body = os.environ.get("TWILIO_ALERT_MESSAGE", DEFAULT_MESSAGE)
    # Nettoyer les espaces dans les numéros si l'utilisateur en a mis
    from_num = os.environ["TWILIO_FROM"].replace(" ", "")
    to_num = os.environ["TWILIO_TO"].replace(" ", "")

    try:
        client = Client(os.environ["TWILIO_ACCOUNT_SID"], os.environ["TWILIO_AUTH_TOKEN"])
        call = client.calls.create(
            twiml=_twiml_say_french(body),
            from_=from_num,
            to=to_num,
        )
        print(f"OK — appel lancé, Call SID : {call.sid}")
    except Exception as exc:
        print(f"Échec : {exc}", file=sys.stderr)
        raise SystemExit(2)


if __name__ == "__main__":
    main()
