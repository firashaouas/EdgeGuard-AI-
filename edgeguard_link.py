"""Liaison robot à 20 Hz et publication MQTT locale."""

import json
from threading import Event, Lock, Thread
from time import monotonic


class EspLink:
    def __init__(self, port, max_age=.65):
        import serial

        self.serial = serial
        self.port = port
        self.max_age = max_age
        self.lock = Lock()
        self.stop = Event()
        self.command = (False, True, -1, 0, 0)
        self.sample = (0, 0, -1, "LINK")
        self.updated = self.answered = 0.
        self.sequence = 0
        self.thread = Thread(target=self.run, daemon=True)
        self.thread.start()

    def submit(self, night, halt, cm, left, right):
        with self.lock:
            self.command = night, halt, cm, left, right
            self.updated = monotonic()

    def read(self):
        with self.lock:
            if monotonic() - self.answered > .35:
                return 0, 0, -1, "LINK"
            return self.sample

    def run(self):
        while not self.stop.is_set():
            try:
                options = {"baudrate": 115200, "timeout": .025}
                if "://" not in self.port:
                    options["write_timeout"] = .15
                with self.serial.serial_for_url(self.port, **options) as wire:
                    self.session(wire)
            except (self.serial.SerialException, OSError, ValueError) as error:
                with self.lock:
                    self.answered = 0.
                print(f"ESP32 {self.port} : {error}", flush=True)
                self.stop.wait(1.)

    def session(self, wire):
        buffer = bytearray()
        try:
            while not self.stop.is_set():
                started = monotonic()
                with self.lock:
                    night, halt, cm, left, right = self.command
                    if started - self.updated > self.max_age:
                        halt, left, right = True, 0, 0
                self.sequence = (self.sequence + 1) % 1000000
                wire.write(f"E,{self.sequence},{int(night)},{int(halt)},{cm},{left},{right}\n".encode())
                buffer.extend(wire.read(1))
                buffer.extend(wire.read(wire.in_waiting))
                while b"\n" in buffer:
                    line, _, remainder = buffer.partition(b"\n")
                    buffer[:] = remainder
                    self.accept(line)
                if len(buffer) > 256:
                    buffer.clear()
                self.stop.wait(max(0., .05 - (monotonic() - started)))
        finally:
            wire.write(f"E,{self.sequence},0,1,-1,0,0\n".encode())

    def accept(self, line):
        parts = line.decode("ascii", errors="replace").strip().split(",")
        if len(parts) != 6 or parts[0] != "R":
            return
        try:
            seq, left, right, cm = map(int, parts[1:5])
        except ValueError:
            return
        if (self.sequence - seq) % 1000000 > 2 or max(abs(left), abs(right)) > 100 or not -1 <= cm <= 500:
            return
        with self.lock:
            self.sample = left, right, cm, parts[5]
            self.answered = monotonic()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=.6)


class Telemetry:
    def __init__(self, host, port, source):
        self.client = None
        self.prefix = f"edgeguard/{source}"
        self.next_status = 0.
        if host:
            import paho.mqtt.client as mqtt

            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
            self.client.will_set(f"{self.prefix}/presence", "offline", qos=1, retain=True)
            self.client.on_connect = self.connected
            self.client.connect_async(host, port, 20)
            self.client.loop_start()

    def connected(self, client, userdata, flags, reason_code, properties):
        if not reason_code.is_failure:
            client.publish(f"{self.prefix}/presence", "online", qos=1, retain=True)

    def alert(self, detections):
        if self.client:
            self.client.publish(f"{self.prefix}/alert", json.dumps({"detections": detections}), qos=1)

    def status(self, night, sample):
        if self.client and monotonic() >= self.next_status:
            self.next_status = monotonic() + 1
            left, right, cm, state = sample
            packet = dict(night=night, left=left, right=right, distance_cm=cm, state=state)
            self.client.publish(f"{self.prefix}/status", json.dumps(packet))

    def close(self):
        if self.client:
            if self.client.is_connected():
                result = self.client.publish(f"{self.prefix}/presence", "offline", qos=1, retain=True)
                result.wait_for_publish(timeout=.5)
            self.client.disconnect()
            self.client.loop_stop()


def night_hour(hour, start, end):
    return start <= hour < end if start < end else hour >= start or hour < end
