"""Surveillance sur Raspberry Pi 4 avec Camera Module CSI et ESP32 USB."""

import argparse
from datetime import datetime
from time import monotonic, sleep

from edgeguard_3d import FireDetector
from edgeguard_link import EspLink, Telemetry, night_hour


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--esp", default="/dev/ttyUSB0")
    parser.add_argument("--mqtt-host", default="127.0.0.1")
    parser.add_argument("--mqtt-port", type=int, default=1883)
    parser.add_argument("--night-start", type=int, default=20)
    parser.add_argument("--night-end", type=int, default=6)
    parser.add_argument("--conf", type=float, default=.45)
    parser.add_argument("--arm", action="store_true", help="Autorise le déplacement du châssis réel")
    args = parser.parse_args()
    if (not all(0 <= h < 24 for h in (args.night_start, args.night_end))
            or args.night_start == args.night_end or not 0 < args.conf < 1):
        parser.error("Choisis deux heures distinctes de 0 à 23 et une confiance entre 0 et 1.")

    from picamera2 import Picamera2

    detector = FireDetector(args.conf, "cpu")
    camera = Picamera2()
    camera.configure(camera.create_video_configuration(main={"size": (640, 384), "format": "RGB888"}))
    telemetry = Telemetry(args.mqtt_host, args.mqtt_port, "robot")
    link = EspLink(args.esp)
    alarm = False
    try:
        camera.start()
        while True:
            started = monotonic()
            frame = camera.capture_array()
            detections = detector.detect(frame)
            if detections and not alarm:
                alarm = True
                labels = [(detector.names[i], round(score, 3)) for _, i, score in detections]
                print("Alerte :", labels, flush=True)
                telemetry.alert(labels)
            night = night_hour(datetime.now().hour, args.night_start, args.night_end)
            armed = args.arm and night and not alarm and monotonic() - started < .60
            link.submit(night, alarm, -1, 35 if armed else 0, 35 if armed else 0)
            telemetry.status(night, link.read())
            sleep(.015)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        telemetry.close()
        camera.close()


if __name__ == "__main__":
    main()
