"""
Surveillance webcam avec YOLOv8 ONNX (détection feu / fumée).
Lancez depuis ce dossier : voir la section __main__.
"""
from __future__ import annotations

import argparse
import os
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import escape

import cv2
import numpy as np
import onnxruntime as ort

# --- Réglages détection (modifiables) ---
DEFAULT_NAMES = ("feu", "fumée")  # 2 classes : ordre selon votre entraînement (0, 1)

CONF_THRESHOLD = 0.45
IOU_THRESHOLD = 0.45
# Durée minimale de détection continue avant alerte (secondes)
ALERT_AFTER_SECONDS = 2.0
# Remise à zéro du compteur si plus aucune détection pendant ce délai
RESET_GRACE_SECONDS = 0.8
INPUT_SIZE = 640

# Twilio (appel vocal en alerte) — définir dans l'environnement :
# TWILIO_ACCOUNT_SID, TWILIO_AUTH_TOKEN, TWILIO_FROM (+numéro Twilio),
# TWILIO_TO (numéro à appeler, format E.164 ex. +33612345678)
TWILIO_ALERT_MESSAGE = (
    "Attention. Un risque de feu ou de fumée a été détecté par le système de surveillance. "
    "Vérifiez la zone immédiatement."
)


def twilio_env_configured() -> bool:
    return all(
        os.environ.get(k)
        for k in (
            "TWILIO_ACCOUNT_SID",
            "TWILIO_AUTH_TOKEN",
            "TWILIO_FROM",
            "TWILIO_TO",
        )
    )


def twiml_say_french(message: str) -> str:
    root = ET.Element("Response")
    say = ET.SubElement(root, "Say")
    say.set("language", "fr-FR")
    say.text = escape(message)
    return ET.tostring(root, encoding="unicode")


def place_twilio_alert_call() -> tuple[bool, str]:
    """
    Lance un appel Twilio avec message vocal. Retourne (succès, détail).
    """
    try:
        from twilio.rest import Client
    except ImportError:
        return False, "paquet 'twilio' non installé (pip install twilio)"

    if not twilio_env_configured():
        return False, "variables TWILIO_ACCOUNT_SID, TWILIO_AUTH_TOKEN, TWILIO_FROM, TWILIO_TO requises"

    sid = os.environ["TWILIO_ACCOUNT_SID"]
    token = os.environ["TWILIO_AUTH_TOKEN"]
    from_num = os.environ["TWILIO_FROM"].replace(" ", "")
    to_num = os.environ["TWILIO_TO"].replace(" ", "")
    body = os.environ.get("TWILIO_ALERT_MESSAGE", TWILIO_ALERT_MESSAGE)

    try:
        client = Client(sid, token)
        twiml = twiml_say_french(body)
        call = client.calls.create(twiml=twiml, from_=from_num, to=to_num)
        return True, f"appel lancé (sid {call.sid})"
    except Exception as exc:
        return False, str(exc)


def letterbox(img: np.ndarray, new_size: int = INPUT_SIZE, color=(114, 114, 114)):
    h, w = img.shape[:2]
    r = min(new_size / h, new_size / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    dw, dh = (new_size - nw) / 2, (new_size - nh) / 2
    if (nw, nh) != (w, h):
        img = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, r, (dw, dh)


def sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-np.clip(x, -50, 50)))


def preprocess(frame_bgr: np.ndarray) -> tuple[np.ndarray, float, tuple[float, float]]:
    im, r, pad = letterbox(frame_bgr)
    im = im[:, :, ::-1]  # BGR -> RGB
    im = im.transpose(2, 0, 1)
    im = np.ascontiguousarray(im, dtype=np.float32) / 255.0
    return np.expand_dims(im, 0), r, pad


def postprocess(
    output: np.ndarray,
    orig_shape: tuple[int, int],
    ratio: float,
    pad_xy: tuple[float, float],
    num_classes: int,
    conf_thres: float,
    iou_thres: float,
) -> list[tuple[np.ndarray, int, float]]:
    """
    output: [1, 4+nc, 8400] -> boîtes xyxy sur l'image d'origine, classe, score.
    """
    pred = output[0].transpose(1, 0)  # [8400, 4+nc]
    boxes_raw = pred[:, :4]
    scores_raw = pred[:, 4 : 4 + num_classes]

    # Logits -> probas si besoin
    if np.max(np.abs(scores_raw)) > 8:
        scores_raw = sigmoid(scores_raw)

    cls_ids = np.argmax(scores_raw, axis=1)
    conf = scores_raw[np.arange(scores_raw.shape[0]), cls_ids]

    mask = conf >= conf_thres
    if not np.any(mask):
        return []

    boxes_raw = boxes_raw[mask]
    conf = conf[mask]
    cls_ids = cls_ids[mask]

    # xywh -> xyxy (coords dans l'espace 640x640)
    cx, cy, w, h = boxes_raw[:, 0], boxes_raw[:, 1], boxes_raw[:, 2], boxes_raw[:, 3]
    x1 = cx - w / 2
    y1 = cy - h / 2
    x2 = cx + w / 2
    y2 = cy + h / 2
    boxes = np.stack([x1, y1, x2, y2], axis=1)

    # Retrait letterbox + scale vers image source
    dw, dh = pad_xy
    boxes[:, [0, 2]] -= dw
    boxes[:, [1, 3]] -= dh
    boxes /= ratio

    oh, ow = orig_shape
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, ow)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, oh)

    # NMS OpenCV (xywh)
    xywh = np.zeros_like(boxes)
    xywh[:, 0] = boxes[:, 0]
    xywh[:, 1] = boxes[:, 1]
    xywh[:, 2] = boxes[:, 2] - boxes[:, 0]
    xywh[:, 3] = boxes[:, 3] - boxes[:, 1]

    idx = cv2.dnn.NMSBoxes(
        bboxes=xywh.tolist(),
        scores=conf.tolist(),
        score_threshold=conf_thres,
        nms_threshold=iou_thres,
    )
    if len(idx) == 0:
        return []
    if isinstance(idx, np.ndarray):
        idx = idx.flatten().tolist()
    else:
        idx = [i[0] if isinstance(i, (list, tuple, np.ndarray)) else i for i in idx]

    return [(boxes[i], int(cls_ids[i]), float(conf[i])) for i in idx]


def build_session(model_path: Path) -> ort.InferenceSession:
    so = ort.SessionOptions()
    so.log_severity_level = 3
    providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
    try:
        return ort.InferenceSession(str(model_path), sess_options=so, providers=providers)
    except Exception:
        return ort.InferenceSession(
            str(model_path), sess_options=so, providers=["CPUExecutionProvider"]
        )


def draw_alert_overlay(frame: np.ndarray, message: str) -> None:
    h, w = frame.shape[:2]
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (w, h), (0, 0, 220), -1)
    cv2.addWeighted(overlay, 0.35, frame, 0.65, 0, frame)
    cv2.putText(
        frame,
        message,
        (40, h // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.2,
        (255, 255, 255),
        3,
        cv2.LINE_AA,
    )
    cv2.putText(
        frame,
        "RISQUE INCENDIE — Verifiez la zone",
        (40, h // 2 + 55),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.85,
        (200, 220, 255),
        2,
        cv2.LINE_AA,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Surveillance feu/fumée (YOLOv8 ONNX)")
    parser.add_argument(
        "--model",
        type=Path,
        default=Path(__file__).resolve().parent / "best.onnx",
        help="Chemin vers best.onnx",
    )
    parser.add_argument("--camera", type=int, default=0, help="Index de la webcam")
    parser.add_argument("--conf", type=float, default=CONF_THRESHOLD)
    parser.add_argument("--alert-sec", type=float, default=ALERT_AFTER_SECONDS)
    parser.add_argument("--grace-sec", type=float, default=RESET_GRACE_SECONDS)
    parser.add_argument(
        "--no-twilio",
        action="store_true",
        help="Ne pas passer d'appel Twilio même si les variables d'environnement sont définies",
    )
    args = parser.parse_args()

    if not args.model.is_file():
        raise SystemExit(f"Modèle introuvable : {args.model}")

    session = build_session(args.model)
    in_name = session.get_inputs()[0].name
    out_name = session.get_outputs()[0].name
    out_shape = session.get_outputs()[0].shape
    nc = int(out_shape[1]) - 4
    names = DEFAULT_NAMES[:nc] if len(DEFAULT_NAMES) >= nc else tuple(f"classe_{i}" for i in range(nc))

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise SystemExit(f"Impossible d'ouvrir la caméra {args.camera}")

    detection_started: float | None = None
    last_seen_detection: float | None = None
    alert_sound_last = 0.0
    twilio_notified_this_incident = False
    night_mode = False  # appels Twilio uniquement si True (toggle avec [C])

    try:
        import winsound  # Windows uniquement
    except ImportError:
        winsound = None  # type: ignore

    print("Surveillance active — [Q] ou [Échap] pour quitter, [C] mode nuit (appels Twilio).")
    print(f"Alerte si détection stable ≥ {args.alert_sec}s (conf ≥ {args.conf}).")
    if args.no_twilio:
        print("Twilio : désactivé (--no-twilio).")
    elif twilio_env_configured():
        print("Twilio : appel seulement en MODE NUIT — appuyez sur [C] pour activer.")
    else:
        print(
            "Twilio : non configuré — définir TWILIO_ACCOUNT_SID, TWILIO_AUTH_TOKEN, "
            "TWILIO_FROM, TWILIO_TO pour un appel vocal à l'alerte."
        )

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        h0, w0 = frame.shape[:2]
        blob, ratio, pad = preprocess(frame)
        t0 = time.perf_counter()
        outs = session.run([out_name], {in_name: blob})[0]
        infer_time = (time.perf_counter() - t0) * 1000

        dets = postprocess(
            outs,
            (h0, w0),
            ratio,
            pad,
            nc,
            args.conf,
            IOU_THRESHOLD,
        )

        now = time.monotonic()
        has_risk = len(dets) > 0

        if has_risk:
            last_seen_detection = now
            if detection_started is None:
                detection_started = now
        else:
            if last_seen_detection is not None and (now - last_seen_detection) > args.grace_sec:
                detection_started = None
                last_seen_detection = None
                twilio_notified_this_incident = False

        risk_seconds = 0.0
        if detection_started is not None and has_risk:
            risk_seconds = now - detection_started

        show_alert = risk_seconds >= args.alert_sec

        for (box, cid, score) in dets:
            x1, y1, x2, y2 = map(int, box)
            label = f"{names[cid]} {score:.2f}"
            color = (0, 80, 255) if cid == 0 else (0, 180, 255)
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            cv2.putText(frame, label, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        status = "OK"
        if has_risk:
            status = f"Détection… {risk_seconds:.1f}s / {args.alert_sec:.1f}s"
        if show_alert:
            status = "ALERTE"
            draw_alert_overlay(frame, "ALERTE FEU / FUMEE")

            if winsound is not None and (now - alert_sound_last) > 2.0:
                try:
                    winsound.MessageBeep(winsound.MB_ICONWARNING)
                except Exception:
                    pass
                alert_sound_last = now

            if (
                night_mode
                and not args.no_twilio
                and not twilio_notified_this_incident
                and twilio_env_configured()
            ):
                ok_twilio, detail = place_twilio_alert_call()
                twilio_notified_this_incident = True
                print(f"Twilio : {detail}" + (" ✓" if ok_twilio else " ✗"))

        cv2.putText(
            frame,
            status,
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (0, 0, 255) if show_alert else (0, 200, 0),
            2,
        )
        mode_label = (
            "MODE NUIT — appels Twilio si alerte"
            if night_mode
            else "Mode jour — pas d'appel Twilio ([C] = nuit)"
        )
        cv2.putText(
            frame,
            mode_label,
            (12, 52),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 220, 255) if night_mode else (140, 140, 140),
            2,
        )
        cv2.putText(
            frame,
            f"{infer_time:.1f} ms",
            (12, h0 - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (200, 200, 200),
            1,
        )

        cv2.imshow("Surveillance feu / fumee (YOLOv8)", frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("c"), ord("C")):
            night_mode = not night_mode
            print(f"Mode nuit : {'activé' if night_mode else 'désactivé'} — Twilio {'oui' if night_mode else 'non'} sur alerte.")
        if key in (ord("q"), ord("Q"), 27):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
