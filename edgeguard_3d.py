"""Premier essai EdgeGuard : caméra PyBullet et YOLO feu/fumée local."""

import argparse
import ast
import math
from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import cv2
import numpy as np
import onnxruntime as ort

from yolo.surveillance_feu_fumee import IOU_THRESHOLD, postprocess, preprocess
from edgeguard_link import EspLink, Telemetry


MODEL = Path(__file__).resolve().parent / "yolo" / "best.onnx"
WIDTH, HEIGHT = 640, 360
STEP = 1 / 240
SIM_STOP_DISTANCE = .60
ROBOT_CLEARANCE = .34  # Rayon couvrant le châssis, les roues et une marge.
SENSOR_OFFSET = .25
PATROL_SPEED = .42
TURN_SPEED = 1.6
STOCK_IGNITION_DELAY = .85
CONTINUE_BOX = (2 * WIDTH - 146, HEIGHT + 28, 2 * WIDTH - 10, HEIGHT + 62)
SOURCE_BOX = (WIDTH - 185, 2, WIDTH - 10, 21)
SCAN_BOX = (2 * WIDTH - 170, 2, 2 * WIDTH - 10, 21)
CAMERA_SCAN_ANGLE = math.radians(45)
CAMERA_SCAN_PERIOD = 6.0


class FireDetector:
    def __init__(self, confidence, device="auto"):
        cpu, cuda = "CPUExecutionProvider", "CUDAExecutionProvider"
        providers = [cpu]
        if device != "cpu" and cuda in ort.get_available_providers():
            if hasattr(ort, "preload_dlls"):
                ort.preload_dlls()
            providers.insert(0, cuda)
        options = ort.SessionOptions()
        options.intra_op_num_threads = 4
        self.session = ort.InferenceSession(str(MODEL), sess_options=options, providers=providers)
        self.device = "CUDA" if cuda in self.session.get_providers() else "CPU"
        if device == "cuda" and self.device != "CUDA":
            raise SystemExit(
                "CUDA indisponible. Vérifie le pilote NVIDIA et installe onnxruntime-gpu[cuda,cudnn]."
            )
        self.input_name = self.session.get_inputs()[0].name
        self.names = ast.literal_eval(self.session.get_modelmeta().custom_metadata_map["names"])
        self.confidence = confidence

    def detect(self, frame):
        tensor, ratio, pad = preprocess(frame)
        inputs = {self.input_name: tensor}
        start = perf_counter()
        output = self.session.run(None, inputs)[0]
        self.inference_ms = (perf_counter() - start) * 1000
        return postprocess(
            output, frame.shape[:2], ratio, pad, len(self.names), self.confidence, IOU_THRESHOLD
        )

    def annotate(self, frame, detections):
        for box, class_id, score in detections:
            x1, y1, x2, y2 = map(int, box)
            color = (45, 128, 255) if self.names[class_id] == "fire" else (208, 210, 192)
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            caption(frame, f"{self.names[class_id]} {score:.0%}", (x1, max(20, y1 - 6)), color)


def flame_texture(phase):
    """État d'une boucle de flammes, à la fois en couleur et en silhouette."""
    y, x = np.mgrid[0:1:256j, -1:1:256j].astype(np.float32)
    heat = np.zeros_like(x)
    for center, tip, width, offset in (
        (-.52, .40, .24, 1.0), (-.28, .25, .28, 2.6),
        (.04, .10, .31, 0.3), (.29, .32, .23, 4.0), (.53, .51, .21, 1.7),
    ):
        tip += .10 * math.sin(phase + offset)
        height = np.clip((y - tip) / (1 - tip), 0, 1)
        axis = center + (.18 * np.sin(y * 12 + phase + offset)
                         + .05 * np.sin(y * 25 - 2 * phase)) * (1 - height)
        shape = 1 - np.abs(x - axis) / (width * height ** .65 + .004)
        texture = .14 * np.sin(19 * x + 28 * y + 2 * phase) * np.sin(33 * y - 9 * x + phase)
        core = np.clip(shape + texture, 0, 1) * (y > tip)
        heat = np.maximum(heat, core * (.78 + .22 * height))
    colors = np.dstack((
        5 + 230 * heat ** 3.2, 9 + 244 * heat ** 1.4, 36 + 219 * heat ** .30
    )).astype(np.uint8)
    return colors, heat > .045


def smoke_texture():
    rng = np.random.default_rng(12)
    y, x = np.mgrid[0:1:256j, -1:1:256j].astype(np.float32)
    noise = sum(
        strength * cv2.resize(rng.random((size, size), dtype=np.float32), (256, 256),
                              interpolation=cv2.INTER_CUBIC)
        for size, strength in ((5, .52), (13, .29), (30, .15), (68, .04))
    )
    width = .17 + .62 * (1 - y)
    envelope = 1 - ((x - .24 * np.sin(y * 8)) / width) ** 2 - ((y - .50) / .52) ** 4
    density = np.clip(envelope + 2.4 * (noise - .53), 0, 1)
    gray = np.clip(86 + 119 * noise - 40 * density + 42 * y, 0, 255).astype(np.uint8)
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR), density > .23


def write_cutout(path, mask, width, height):
    """Découpe les faces autour de la silhouette avec des coordonnées UV."""
    rows, cols = mask.shape
    lines = []
    index = 1
    for top in range(0, rows, 4):
        bottom = min(top + 4, rows)
        spans = np.flatnonzero(np.diff(np.r_[False, mask[(top + bottom) // 2], False]))
        for left, right in spans.reshape(-1, 2):
            corners = ((right, bottom), (right, top), (left, top), (left, bottom))
            for x, y in corners:
                u, v = x / cols, 1 - y / rows
                lines.append(f"v 0 {(0.5 - u) * width:.6f} {v * height:.6f}\nvt {u:.6f} {v:.6f}\n")
            face = [f"{i}/{i}" for i in range(index, index + 4)]
            lines.append(f"f {face[0]} {face[1]} {face[2]}\nf {face[0]} {face[2]} {face[3]}\n")
            index += 4
    path.write_text("".join(lines), encoding="ascii")


class PersistentDetections:
    """Confirm each region independently across consecutive camera frames."""

    def __init__(self, seconds=0.5):
        self.seconds = seconds
        self.tracks = []

    @staticmethod
    def overlap(a, b):
        x1, y1, x2, y2 = map(float, a)
        u1, v1, u2, v2 = map(float, b)
        common = max(0, min(x2, u2) - max(x1, u1)) * max(0, min(y2, v2) - max(y1, v1))
        union = (x2 - x1) * (y2 - y1) + (u2 - u1) * (v2 - v1) - common
        return common / union if union > 0 else 0.

    def update(self, detections, now):
        current, confirmed = [], []
        for detection in sorted(detections, key=lambda item: item[2], reverse=True):
            box, label, score = detection
            iou, index = max(
                ((self.overlap(box, previous), i)
                 for i, (previous, kind, _) in enumerate(self.tracks) if kind == label),
                default=(0., -1)
            )
            since = self.tracks.pop(index)[2] if iou >= .2 else now
            current.append((box, label, since))
            if now - since >= self.seconds:
                confirmed.append(detection)
        self.tracks = current
        return confirmed


class DetectionAlert:
    def __init__(self):
        self.active = False
        self.acknowledged = False
        self.clear_since = None

    def update(self, detections, now):
        # Une chute brève du score ne sépare pas deux incidents.
        if detections:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = now
        elif now - self.clear_since >= 2:
            self.acknowledged = False
        if detections and not self.active and not self.acknowledged:
            self.active = True
            return True
        return False

    def resume(self, now):
        if self.active:
            self.active = False
            self.acknowledged = self.clear_since is None or now - self.clear_since < 2


def caption(frame, message, position, color=(242, 242, 242)):
    cv2.putText(frame, message, position, cv2.FONT_HERSHEY_SIMPLEX, .53, (12, 15, 19), 4, cv2.LINE_AA)
    cv2.putText(frame, message, position, cv2.FONT_HERSHEY_SIMPLEX, .53, color, 1, cv2.LINE_AA)


def warehouse_floor():
    """Béton ciré, zones de circulation et traces peintes à l'échelle de l'entrepôt."""
    width, height = 1200, 852
    rng = np.random.default_rng(17)
    grain = rng.normal(0, 1.6, (height, width))
    mottling = cv2.resize(rng.normal(0, 3.4, (28, 40)), (width, height), interpolation=cv2.INTER_CUBIC)
    y, x = np.ogrid[:height, :width]
    light = sum(17 * np.exp(-((x - cx) ** 2 / 21000 + (y - cy) ** 2 / 11000))
                for cx, cy in ((220, 145), (615, 412), (970, 162), (950, 655)))
    floor = np.clip(np.array([68, 65, 62]) + (grain + mottling + light)[..., None], 0, 255).astype(np.uint8)
    for column in (300, 600, 900):
        cv2.line(floor, (column, 0), (column, height), (57, 55, 53), 2, cv2.LINE_AA)
    for row in (284, 568):
        cv2.line(floor, (0, row), (width, row), (57, 55, 53), 2, cv2.LINE_AA)
    yellow = (39, 153, 201)
    for row in (76, 212, 472, 609):
        cv2.line(floor, (36, row), (1164, row), yellow, 3, cv2.LINE_AA)
    for column in range(74, 1130, 90):
        cv2.line(floor, (column, 143), (column + 39, 143), (61, 132, 163), 2, cv2.LINE_AA)
    cv2.rectangle(floor, (60, 657), (1140, 809), (119, 138, 141), 2, cv2.LINE_AA)
    for column, label in ((116, "STOCK A"), (488, "STOCK B"), (816, "STOCK C")):
        cv2.putText(floor, label, (column, 645), cv2.FONT_HERSHEY_SIMPLEX, .65, (170, 184, 187), 2, cv2.LINE_AA)
    return floor


class Factory:
    def __init__(self, bullet, directory, fire_photo, renderer=None):
        self.p = bullet
        self.renderer = bullet.ER_TINY_RENDERER if renderer is None else renderer
        self.night = False
        self.target_yaw = None
        self.solid_bodies = set()
        bullet.setGravity(0, 0, -9.81)
        bullet.setTimeStep(STEP)
        self.build_warehouse(directory)
        self.robot = self.box((-3.25, 2.36, .15), (.23, .18, .12), (.10, .11, .12, 1), mass=1)
        bullet.changeDynamics(self.robot, -1, lateralFriction=.05, angularDamping=.95)
        self.build_robot_details()
        self.build_effects(directory, fire_photo)

    def build_warehouse(self, directory):
        p = self.p
        self.box((0, 0, -.19), (22, 22, .05), (.14, .17, .20, 1), solid=False)
        self.floor = self.box((0, 0, -.08), (5, 3.55, .08), (.29, .32, .35, 1))
        mesh, texture = directory / "floor.obj", directory / "floor.png"
        mesh.write_text(
            "v -5 -3.55 0\nv 5 -3.55 0\nv 5 3.55 0\nv -5 3.55 0\n"
            "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nf 1/1 2/2 3/3\nf 1/1 3/3 4/4\n",
            encoding="ascii",
        )
        if not cv2.imwrite(str(texture), warehouse_floor()):
            raise RuntimeError("Impossible de créer la texture du sol.")
        visual = p.createVisualShape(p.GEOM_MESH, fileName=str(mesh))
        surface = p.createMultiBody(baseVisualShapeIndex=visual, basePosition=(0, 0, .001))
        p.changeVisualShape(surface, -1, textureUniqueId=p.loadTexture(str(texture)))
        self.box((-3.25, 2.36, .003), (.43, .26, .001), (.17, .37, .40, 1), solid=False)
        for dx in (-.42, .42):
            self.box((-3.25 + dx, 2.36, .005), (.014, .26, .001), (.49, .79, .74, 1), solid=False)

        ivory, steel = (.80, .82, .83, 1), (.28, .32, .36, 1)
        for y in (-3.55, 3.55):
            height = .58 if y < 0 else 2.75
            self.box((0, y, height / 2), (5, .07, height / 2), ivory)
            self.box((0, y, .19), (5, .083, .19), steel, solid=False)
            self.box((0, y, .40), (5, .088, .024), (.86, .66, .22, 1), solid=False)
            for x in (-4.7, -2.4, 0, 2.4, 4.7):
                self.box((x, y, height / 2), (.055, .12, height / 2),
                         (.69, .72, .75, 1), solid=False)
        for x in (-5, 5):
            self.box((x, 0, 1.375), (.07, 3.55, 1.375), ivory)
            self.box((x, 0, .19), (.086, 3.55, .19), steel, solid=False)
        self.box((4.88, 1.65, 1.02), (.04, .84, 1.02), steel)
        for index in range(12):
            self.box((4.86, 1.65, .15 + index * .154), (.022, .77, .062),
                     (.44, .50, .55, 1), solid=False)
        self.box((4.85, -.71, .99), (.024, .38, .99), (.16, .22, .27, 1))
        self.box((4.82, -.71, 2.13), (.018, .17, .065), (.16, .70, .43, 1), solid=False)
        self.box((4.81, -.45, .99), (.012, .06, .018), (.72, .75, .76, 1), solid=False)
        roof = [((0, 0, 2.79), (5, 3.55, .05), (.67, .70, .72, 1))]
        for x in (-3.5, 0, 3.5):
            roof.append(((x, 0, 2.67), (.055, 3.5, .075), steel))
            for y in (-1.9, .20, 2.20):
                roof.append(((x + .74, y, 2.73), (.51, .075, .026), (.98, .98, .94, 1)))
        self.roof = [(self.box(position, size, color, solid=False), position)
                     for position, size, color in roof]
        self.roof_visible = True
        for x in (-2.7, 0, 2.7):
            self.box((x, .75, .56), (.80, .50, .56), (.17, .41, .50, 1))
            self.box((x, .75, 1.10), (.83, .53, .055), (.32, .50, .57, 1), solid=False)
            self.box((x + .40, 1.27, .86), (.21, .025, .14), (.08, .13, .16, 1), solid=False)
            self.box((x + .40, 1.30, .90), (.14, .01, .065), (.14, .67, .54, 1), solid=False)
            self.box((x - .11, 1.255, .86), (.33, .012, .11), (.24, .50, .59, 1), solid=False)
            self.box((x + .66, .65, 1.19), (.037, .037, .058), (.95, .57, .19, 1), solid=False)
            for slot in (-.50, -.32, -.14):
                self.box((x + slot, 1.255, .65), (.045, .012, .24), (.10, .20, .23, 1), solid=False)
            for level in (.10, .52, .94):
                self.box((x, -2.25, level), (.84, .50, .035), (.21, .32, .41, 1))
            for dx in (-.82, .82):
                for dy in (-.46, .46):
                    self.box((x + dx, -2.25 + dy, .52), (.038, .038, .52), (.24, .39, .51, 1))
            for dx, level in ((-.43, .26), (.18, .24), (-.10, .70), (.47, .68)):
                self.carton(x + dx, -2.25, level, (.23, .30, .14))
        self.pallet(-3.98, -2.74)
        self.pallet(3.96, -.84)
        self.carton(3.96, -.84, .26, (.31, .27, .15))
        self.carton(3.87, -.82, .54, (.22, .21, .13))
        self.carton(-1.2, 1.5, .25, (.24, .24, .25))
        self.build_incident_rack()

    def build_incident_rack(self):
        x, y = -.57, 3.18
        steel = (.22, .34, .45, 1)
        for dx in (-.63, .63):
            for dy in (-.24, .24):
                self.box((x + dx, y + dy, .65), (.025, .025, .65), steel)
        for z in (.12, .63, 1.19):
            self.box((x, y, z), (.65, .26, .024), steel)
            self.box((x, y - .263, z), (.65, .012, .039), (.86, .48, .16, 1), solid=False)
        self.incident_carton = self.carton(x - .33, y - .045, .30, (.24, .17, .15))
        self.carton(x + .25, y, .28, (.24, .16, .13))
        self.carton(x + .29, y, .78, (.21, .16, .12))
        self.carton(x - .20, y + .02, .76, (.16, .14, .10))
        # Le foyer commence au bord du carton, côté allée.
        self.stock_source = (x - .47, y - .20, .395, .36)

    def carton(self, x, y, z, size):
        w, d, h = size
        body = self.box((x, y, z), size, (.63, .45, .28, 1))
        self.box((x, y, z + h + .002), (.033, d, .003), (.76, .60, .40, 1), solid=False)
        self.box((x + .32 * w, y + d + .005, z + .26 * h), (.075, .006, .039),
                 (.88, .86, .77, 1), solid=False)
        for k in (-3, -1, 0, 2, 4):
            self.box((x + .32 * w + k * .014, y + d + .012, z + .26 * h),
                     (.003, .002, .024), (.23, .23, .22, 1), solid=False)
        return body

    def pallet(self, x, y):
        for offset in (-.25, 0, .25):
            self.box((x + offset, y, .039), (.045, .32, .039), (.50, .35, .21, 1))
        for index, offset in enumerate((-.26, -.13, 0, .13, .26)):
            self.box((x, y + offset, .087), (.33, .042, .022),
                     (.71 + .025 * (index % 3), .53, .31, 1))

    def build_robot_details(self):
        bullet = self.p
        self.robot_details = []
        wheel = bullet.createVisualShape(
            bullet.GEOM_CYLINDER, radius=.10, length=.055, rgbaColor=(.08, .10, .12, 1)
        )
        wheel_rotation = bullet.getQuaternionFromEuler((math.pi / 2, 0, 0))
        for y in (-.20, .20):
            for x in (-.13, .13):
                body = bullet.createMultiBody(baseVisualShapeIndex=wheel)
                self.robot_details.append((body, (x, y, -.02), wheel_rotation))
        self.camera_body = self.box((0, 0, 0), (.04, .065, .045), (.10, .16, .20, 1), solid=False)
        identity = (0, 0, 0, 1)
        hidden = (0, 0, -4)
        for offset, size, color in (
            ((0, 0, .127), (.205, .155, .008), (.59, .41, .25, 1)),   # plateau en bois
            ((-.115, 0, .149), (.068, .095, .016), (.20, .48, .12, 1)),  # bloc batterie
            ((.045, .073, .15), (.052, .052, .012), (.56, .10, .13, 1)), # L298N
            ((.045, -.065, .151), (.054, .044, .015), (.09, .36, .24, 1)), # Pi
            ((-.077, -.114, .165), (.032, .018, .010), (.05, .38, .54, 1)), # OLED
        ):
            body = self.box(hidden, size, color, solid=False)
            self.robot_details.append((body, offset, identity))
        sensor = bullet.createVisualShape(
            bullet.GEOM_CYLINDER, radius=.022, length=.012, rgbaColor=(.73, .75, .76, 1)
        )
        orientation = bullet.getQuaternionFromEuler((0, math.pi / 2, 0))
        for lateral in (-.046, .046):
            body = bullet.createMultiBody(baseVisualShapeIndex=sensor, basePosition=hidden)
            self.robot_details.append((body, (.235, lateral, .064), orientation))

    def build_effects(self, directory, fire_photo):
        bullet = self.p
        self.flame_layers = []
        self.flame_frame = None
        self.hidden = (0, 0, -4)
        if fire_photo is not None:
            fire = cv2.imread(str(fire_photo))
            if fire is None:
                raise ValueError(f"Photo de feu illisible : {fire_photo}")
            self.flame_layers.append(tuple(self.effect_mesh(
                directory, "photo", fire, np.ones(fire.shape[:2], dtype=bool), 1.04, 1.04
            )))
        else:
            for index in range(16):
                fire, fire_mask = flame_texture(math.tau * index / 16)
                self.flame_layers.append(tuple(self.effect_mesh(
                    directory, f"flame_{index}", fire, fire_mask, 1.06, 1.14, copies=2
                )))
        smoke, smoke_mask = smoke_texture()
        self.smoke, = self.effect_mesh(directory, "smoke", smoke, smoke_mask, 1.18, 1.18)
        self.logs = [
            (self.box(self.hidden, (.28, .048, .052), (.20, .095, .045, 1), solid=False), offset, angle)
            for offset, angle in ((-.22, .38), (-.09, -.36), (.08, .25), (.24, -.38))
        ]
        ember = bullet.createVisualShape(bullet.GEOM_SPHERE, radius=.011, rgbaColor=(1, .46, .08, 1))
        self.embers = [bullet.createMultiBody(baseVisualShapeIndex=ember, basePosition=self.hidden)
                       for _ in range(12)]
        self.effect = None
        self.source = (0., 0., 0., 0.)
        self.effect_time = 0.
        self.stock_incident = False
        self.sim_time = 0.
        self.animate_effect()

    def effect_mesh(self, directory, name, pixels, mask, width, height, copies=1):
        mesh, texture = directory / f"{name}.obj", directory / f"{name}.png"
        write_cutout(mesh, mask, width, height)
        if not cv2.imwrite(str(texture), pixels):
            raise RuntimeError(f"Impossible de créer la texture {name}.")
        visual = self.p.createVisualShape(self.p.GEOM_MESH, fileName=str(mesh))
        texture_id = self.p.loadTexture(str(texture))
        if texture_id < 0:
            raise RuntimeError(f"PyBullet ne peut pas charger {texture}.")
        bodies = []
        for _ in range(copies):
            body = self.p.createMultiBody(baseVisualShapeIndex=visual, basePosition=self.hidden)
            self.p.changeVisualShape(body, -1, textureUniqueId=texture_id)
            bodies.append(body)
        return bodies

    def box(self, position, half_extents, color, mass=0, solid=True):
        p = self.p
        visual = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
        collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents) if solid else -1
        body = p.createMultiBody(
            baseMass=mass, baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual, basePosition=position,
        )
        if solid:
            self.solid_bodies.add(body)
        return body

    def toggle_effect(self, effect):
        if self.stock_incident:
            self.end_stock_incident()
        if effect == self.effect:
            self.effect = None
            return
        (x, y, _), yaw = self.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        distance = min(1.9, self.front_distance() + .13)
        if distance >= .9:
            self.source = (x + distance * c, y + distance * s, 0., yaw)
            self.effect = effect
            self.effect_time = 0.

    def start_stock_incident(self):
        self.source = self.stock_source
        self.effect = "smoke"
        self.effect_time = 0.
        self.stock_incident = True
        print("Scénario stock : fumée au rayon nord.", flush=True)

    def end_stock_incident(self):
        self.stock_incident = False
        self.effect = None
        self.p.changeVisualShape(self.incident_carton, -1, rgbaColor=(.63, .45, .28, 1))

    def animate_effect(self):
        x, y, origin_z, yaw = self.source
        t = self.effect_time
        p = self.p
        if self.stock_incident and self.effect == "smoke" and t >= STOCK_IGNITION_DELAY:
            self.effect = "fire"
            p.changeVisualShape(self.incident_carton, -1, rgbaColor=(.27, .17, .11, 1))
            print("Scénario stock : flammes sur le carton.", flush=True)
        rotation = p.getQuaternionFromEuler((0, 0, yaw))
        fire = self.effect == "fire"
        smoke = self.effect in ("fire", "smoke")
        c, s = math.cos(yaw), math.sin(yaw)
        frame = int(t * 18) % len(self.flame_layers) if fire else None
        if frame != self.flame_frame:
            if self.flame_frame is not None:
                for layer in self.flame_layers[self.flame_frame]:
                    p.resetBasePositionAndOrientation(layer, self.hidden, rotation)
            self.flame_frame = frame
        if frame is not None:
            for layer, angle in zip(self.flame_layers[frame], (-.12, math.pi / 2 + .18)):
                orbit = p.getQuaternionFromEuler((0, 0, yaw + angle))
                p.resetBasePositionAndOrientation(layer, (x, y, origin_z + .075), orbit)
        for log, offset, angle in self.logs:
            wood_angle = p.getQuaternionFromEuler((0, 0, yaw + angle))
            p.resetBasePositionAndOrientation(log, (x - offset * s, y + offset * c, .055)
                                              if fire and not self.stock_incident else self.hidden, wood_angle)
        for index, ember in enumerate(self.embers):
            life = (t * (.55 + .05 * (index % 3)) + index / len(self.embers)) % 1
            lateral = .26 * math.sin(index * 2.4) + .16 * life * math.sin(index * 6 + life * 3)
            depth = .25 * math.cos(index * 2.4) + .20 * life
            position = (x + depth * c - lateral * s, y + depth * s + lateral * c,
                        origin_z + .37 + 1.19 * life)
            p.resetBasePositionAndOrientation(ember, position if fire else self.hidden, rotation)
        drift = (.41 if fire else .04) + (.085 if fire else .025) * math.sin(t * 2.1)
        smoke_z = (.70 if fire else .10) + (.04 if fire else .027) * math.sin(t * 3)
        behind = .32 if fire else 0
        if self.stock_incident:
            behind, drift = -.18, -.17 + .055 * math.sin(t * 2.1)
        smoke_position = (x + behind * c - drift * s, y + behind * s + drift * c,
                          origin_z + smoke_z)
        p.resetBasePositionAndOrientation(self.smoke, smoke_position if smoke else self.hidden, rotation)

    def pose(self):
        position, rotation = self.p.getBasePositionAndOrientation(self.robot)
        return position, self.p.getEulerFromQuaternion(rotation)[2]

    def front_distance(self):
        (x, y, z), yaw = self.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        # Couvre les roues et la hauteur de la caméra, en plus du centre.
        starts = [
            (x + SENSOR_OFFSET * c - lateral * s, y + SENSOR_OFFSET * s + lateral * c, height)
            for height in (.10, z + .27)
            for lateral in (-.22, 0., .22)
        ]
        ends = [(sx + 1.5 * c, sy + 1.5 * s, height) for sx, sy, height in starts]
        ray_distance = 1.5 * min(hit[2] for hit in self.p.rayTestBatch(starts, ends))
        corridor = self.travel_clearance(x, y, yaw, 1.5)
        return min(ray_distance, corridor + ROBOT_CLEARANCE - SENSOR_OFFSET)

    def travel_clearance(self, x, y, yaw, limit):
        """Distance que le centre peut parcourir avec la marge du châssis."""
        dx, dy = math.cos(yaw), math.sin(yaw)
        r = ROBOT_CLEARANCE
        end_x, end_y = x + limit * dx, y + limit * dy
        bodies = self.p.getOverlappingObjects(
            (min(x, end_x) - r, min(y, end_y) - r, .01),
            (max(x, end_x) + r, max(y, end_y) + r, .46),
        )
        clearance = limit
        for body, link in bodies or ():
            if body not in self.solid_bodies or body in (self.floor, self.robot):
                continue
            lower, upper = self.p.getAABB(body, link)
            if upper[2] < .01 or lower[2] > .46:
                continue
            # Intersection du trajet avec l'enveloppe élargie de l'obstacle.
            entry, exit_ = 0., clearance
            for origin, direction, low, high in zip((x, y), (dx, dy), lower, upper):
                low, high = low - r, high + r
                if abs(direction) < 1e-9:
                    if not low <= origin <= high:
                        break
                    continue
                first, last = sorted(((low - origin) / direction, (high - origin) / direction))
                entry, exit_ = max(entry, first), min(exit_, last)
                if entry > exit_:
                    break
            else:
                clearance = entry
        return clearance

    def patrol_command(self, distance):
        (x, y, _), yaw = self.pose()
        if self.target_yaw is not None:
            remaining = math.remainder(self.target_yaw - yaw, math.tau)
            if abs(remaining) > .06:
                return 0., math.copysign(TURN_SPEED, remaining)
            self.target_yaw = None
        if distance > SIM_STOP_DISTANCE:
            return PATROL_SPEED, 0.

        minimum = SIM_STOP_DISTANCE + SENSOR_OFFSET - ROBOT_CLEARANCE + .15
        best_score, best_angle = -math.inf, None
        for degrees in (30, -30, 45, -45, 60, -60, 90, -90, 120, -120, 150, -150, 179):
            angle = math.radians(degrees)
            clear = self.travel_clearance(x, y, yaw + angle, 2.)
            score = clear - .004 * abs(degrees)
            if clear >= minimum and score > best_score:
                best_score, best_angle = score, angle
        if best_angle is None:
            return 0., 0.
        self.target_yaw = yaw + best_angle
        return 0., math.copysign(TURN_SPEED, best_angle)

    def move(self, speed, turn, steps):
        self.sim_time += steps * STEP
        self.effect_time += steps * STEP
        for _ in range(steps):
            (x, y, _), yaw = self.pose()
            if speed > 0 and self.front_distance() <= SIM_STOP_DISTANCE:
                speed = 0.
            if turn:
                if self.target_yaw is not None:
                    remaining = math.remainder(self.target_yaw - yaw, math.tau)
                    if math.copysign(1., turn) * remaining <= .04:
                        turn = 0.
                if self.travel_clearance(x, y, yaw, .005) == 0.:
                    turn = 0.
            self.p.resetBaseVelocity(
                self.robot, (speed * math.cos(yaw), speed * math.sin(yaw), 0), (0, 0, turn)
            )
            self.p.stepSimulation()

    def render(self, camera, camera_yaw=0.):
        p = self.p
        onboard = camera == "onboard"
        if self.roof_visible != onboard:
            for body, position in self.roof:
                p.resetBasePositionAndOrientation(body, position if onboard else (0, 0, -6), (0, 0, 0, 1))
            self.roof_visible = onboard
        if onboard:
            (x, y, z), yaw = self.pose()
            c, s = math.cos(yaw), math.sin(yaw)
            eye = (x + .25 * c, y + .25 * s, z + .27)
            direction = yaw + camera_yaw
            target = (eye[0] + math.cos(direction), eye[1] + math.sin(direction), eye[2])
        else:
            position, rotation = p.getBasePositionAndOrientation(self.robot)
            for body, offset, local_rotation in self.robot_details:
                visual_pose = p.multiplyTransforms(position, rotation, offset, local_rotation)
                p.resetBasePositionAndOrientation(body, *visual_pose)
            camera_rotation = p.getQuaternionFromEuler((0, 0, camera_yaw))
            camera_pose = p.multiplyTransforms(position, rotation, (.19, 0, .14), camera_rotation)
            p.resetBasePositionAndOrientation(self.camera_body, *camera_pose)
            if camera == "follow":
                x, y, z = position
                yaw = p.getEulerFromQuaternion(rotation)[2]
                c, s = math.cos(yaw), math.sin(yaw)
                eye, target = (x - 1.1 * c, y - 1.1 * s, z + 2.7), (x + .3 * c, y + .3 * s, z)
            else:
                eye, target = (-2.1, -8.1, 12.8), (0, 0, .47)
        view = p.computeViewMatrix(eye, target, (0, 0, 1))
        fov = 44 if camera == "overview" else 55
        projection = p.computeProjectionMatrixFOV(fov, WIDTH / HEIGHT, .03, 30)
        _, _, rgba, _, _ = p.getCameraImage(
            WIDTH, HEIGHT, view, projection, renderer=self.renderer,
            flags=p.ER_NO_SEGMENTATION_MASK, shadow=int(self.renderer == p.ER_BULLET_HARDWARE_OPENGL),
            lightDirection=(-3, -4, 8),
        )
        pixels = np.asarray(rgba, dtype=np.uint8).reshape(HEIGHT, WIDTH, 4)
        image = cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
        if self.night and not onboard:
            image = cv2.convertScaleAbs(image, alpha=.79)
        return image


def fit_preview(frame):
    h, w = frame.shape[:2]
    scale = min(WIDTH / w, HEIGHT / h)
    w, h = round(w * scale), round(h * scale)
    x, y = (WIDTH - w) // 2, (HEIGHT - h) // 2
    preview = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    preview[y:y+h, x:x+w] = cv2.resize(frame, (w, h))
    return preview


def run_demo(args, detector):
    try:
        import pybullet as p
    except ModuleNotFoundError:
        raise SystemExit("PyBullet est absent. Installez-le avec python -m pip install pybullet.") from None

    client = p.connect(p.GUI if args.renderer == "opengl" else p.DIRECT)
    if client < 0:
        raise RuntimeError("Connexion PyBullet impossible.")
    pygame = None
    link = None
    telemetry = None
    webcam = None
    use_pc = args.webcam is not None
    source_error = False
    try:
        telemetry = Telemetry(args.mqtt_host, args.mqtt_port, "sim")
        link = EspLink(args.esp) if args.esp else None
        if not args.frames:
            import pygame

            pygame.display.init()
            window = pygame.display.set_mode((2 * WIDTH, HEIGHT + 95))
            pygame.display.set_caption("EdgeGuard 3D")
            x1, y1, x2, y2 = CONTINUE_BOX
            continue_button = pygame.Rect(x1, y1, x2 - x1, y2 - y1)
            x1, y1, x2, y2 = SOURCE_BOX
            source_button = pygame.Rect(x1, y1, x2 - x1, y2 - y1)
            x1, y1, x2, y2 = SCAN_BOX
            scan_button = pygame.Rect(x1, y1, x2 - x1, y2 - y1)
        renderer = p.ER_BULLET_HARDWARE_OPENGL if args.renderer == "opengl" else p.ER_TINY_RENDERER
        with TemporaryDirectory() as directory:
            factory = Factory(p, Path(directory), args.fire_photo, renderer)
            auto = True
            external_camera = "overview"
            alert = DetectionAlert()
            persistence = PersistentDetections()
            initial_position, _ = factory.pose()
            iterations = 0
            last_tick = perf_counter()
            next_scene_render = 0.0
            samples = deque(maxlen=30)
            ticks = deque(maxlen=31)
            source_frames = 0
            stock_pending = not use_pc and args.stock_at > 0 and not (args.fire_at or args.smoke_at)
            patrol_started_at = None
            scan_started_at = None
            print(f"YOLO sur {detector.device} | Rendu {args.renderer}", flush=True)
            while True:
                factory.night = factory.sim_time >= args.night_after
                if (stock_pending and patrol_started_at is not None
                        and factory.sim_time - patrol_started_at >= args.stock_at):
                    factory.start_stock_incident()
                    next_scene_render = 0.
                    stock_pending = False
                if args.fire_at == iterations + 1:
                    factory.toggle_effect("fire")
                if args.smoke_at == iterations + 1:
                    factory.toggle_effect("smoke")
                factory.animate_effect()
                camera_yaw = 0.
                if scan_started_at is not None:
                    phase = math.tau * (perf_counter() - scan_started_at) / CAMERA_SCAN_PERIOD
                    camera_yaw = CAMERA_SCAN_ANGLE * math.sin(phase)
                if use_pc:
                    if webcam is None:
                        webcam = cv2.VideoCapture(args.webcam or 0)
                        webcam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    ok, camera = webcam.read()
                    if not ok or camera is None or not camera.size:
                        webcam.release()
                        webcam = None
                        use_pc = False
                        source_error = True
                        persistence = PersistentDetections()
                        samples.clear()
                        ticks.clear()
                        source_frames = 0
                        print("Webcam indisponible. Retour a la camera 3D.", flush=True)
                        if args.frames:
                            raise RuntimeError("Webcam indisponible")
                if not use_pc:
                    camera = factory.render("onboard", camera_yaw)
                started = perf_counter()
                detections = detector.detect(camera)
                elapsed_ms = (perf_counter() - started) * 1000
                detections = persistence.update(detections, started)
                source_frames += 1
                ticks.append(perf_counter())
                if source_frames > 3:
                    samples.append((detector.inference_ms, elapsed_ms))
                fps = (len(ticks) - 1) / max(1e-6, ticks[-1] - ticks[0])
                source = "WEBCAM PC" if use_pc else "CAMERA 3D"
                if samples:
                    inference, total = np.mean(samples, axis=0)
                    p95 = np.percentile([pair[0] for pair in samples], 95)
                    stats = (f"Inference {inference:.1f} ms   |   P95 {p95:.1f} ms   |   "
                             f"Detection totale {total:.1f} ms   |   {fps:.1f} FPS   |   {len(samples)} images")
                else:
                    stats = "Initialisation YOLO..."
                if alert.update(detections, perf_counter()):
                    detected = [(detector.names[i], round(s, 3)) for _, i, s in detections]
                    print("Alerte locale", source, detected, flush=True)
                    telemetry.alert(detected)
                distance = factory.front_distance()
                reply = link.read() if link else (0, 0, round(100 * distance), "LOCAL")
                telemetry.status(factory.night, reply)
                detector.annotate(camera, detections)
                state = "ALERTE - ARRET" if alert.active else ("AUTO" if auto else "MANUEL")
                blocked = distance <= SIM_STOP_DISTANCE
                if factory.target_yaw is not None and not alert.active:
                    _, yaw = factory.pose()
                    remaining = math.remainder(factory.target_yaw - yaw, math.tau)
                    state = "EVITEMENT - " + ("GAUCHE" if remaining > 0 else "DROITE")
                elif blocked and not alert.active:
                    state = "OBSTACLE - ARRET"
                if not alert.active and not factory.night:
                    state = "JOUR - BASE"
                elif link and not alert.active and reply[3] in ("LINK", "OFF", "SENSOR", "NEAR"):
                    state = {
                        "LINK": "ATTENTE ESP32", "OFF": "MOTEURS COUPES",
                        "SENSOR": "CAPTEUR INDISPONIBLE", "NEAR": "OBSTACLE - ARRET",
                    }[reply[3]]
                now = perf_counter()
                if now >= next_scene_render or iterations + 1 in (args.fire_at, args.smoke_at):
                    scene = factory.render(external_camera, camera_yaw)
                    next_scene_render = now + .12
                display = np.full((HEIGHT + 95, 2 * WIDTH, 3), (24, 20, 16), dtype=np.uint8)
                display[23:HEIGHT + 23, :WIDTH] = scene
                display[23:HEIGHT + 23, WIDTH:] = fit_preview(camera) if use_pc else camera
                title = "VUE HAUTE  /  SUIVI DU ROBOT" if external_camera == "follow" else "USINE 3D  /  VUE GENERALE"
                caption(display, title, (10, 17))
                caption(display, f"{source}  /  YOLO {detector.device}", (WIDTH + 10, 17))
                caption(display, stats, (10, HEIGHT + 86), (175, 225, 190))
                if source_error:
                    caption(display, "Webcam indisponible - C pour reessayer", (870, HEIGHT + 86), (80, 140, 255))
                x1, y1, x2, y2 = SOURCE_BOX
                cv2.rectangle(display, (x1, y1), (x2, y2), (110, 78, 36), cv2.FILLED)
                caption(display, "C : CAMERA 3D" if use_pc else "C : WEBCAM PC", (x1 + 14, 16))
                scanning = scan_started_at is not None
                if not use_pc:
                    x1, y1, x2, y2 = SCAN_BOX
                    cv2.rectangle(display, (x1, y1), (x2, y2), (67, 114, 56) if scanning else (71, 57, 43), cv2.FILLED)
                    caption(display, "RECENTRER" if scanning else "BALAYER LA CAMERA", (x1 + 8, 16))
                caption(display, "G incident au rayon   F feu   S fumee   V changer de vue", (10, HEIGHT + 41))
                clock = "NUIT" if factory.night else "JOUR"
                remaining = max(0., args.night_after - factory.sim_time)
                caption(display, f"{clock}  |  Nuit dans {remaining:.1f}s   M auto   Z/Q/D piloter",
                        (10, HEIGHT + 62))
                caption(display, f"{state}  |  Avant {distance:.2f} m  |  {len(detections)} detection(s)",
                        (WIDTH + 10, HEIGHT + 45), (80, 140, 255) if alert.active else (210, 237, 231))
                if factory.stock_incident:
                    phase = "FUMEE" if factory.effect == "smoke" else "FLAMMES"
                    caption(display, f"SCENARIO  /  RAYON NORD  /  {phase}", (WIDTH + 10, HEIGHT + 63))
                elif link:
                    caption(display, f"ESP32 {reply[3]}  |  G {reply[0]:+d}  D {reply[1]:+d}",
                            (WIDTH + 10, HEIGHT + 63))
                if alert.active:
                    x1, y1, x2, y2 = CONTINUE_BOX
                    cv2.rectangle(display, (x1, y1), (x2, y2), (48, 110, 172), cv2.FILLED)
                    caption(display, "CONTINUER", (x1 + 24, y1 + 23))

                iterations += 1
                if args.frames and iterations >= args.frames:
                    print(source, stats, flush=True)
                    if args.output and not cv2.imwrite(str(args.output), display):
                        raise RuntimeError(f"Impossible d'enregistrer {args.output}.")
                    position, _ = factory.pose()
                    displacement = math.dist(initial_position[:2], position[:2])
                    print(f"{iterations} image(s) | Déplacement {displacement:.2f} m | État final {state}")
                    break
                forward, turn, steps = False, 0, 16
                if pygame is not None:
                    rgb = cv2.cvtColor(display, cv2.COLOR_BGR2RGB)
                    window.blit(pygame.image.frombuffer(rgb, (2 * WIDTH, HEIGHT + 95), "RGB"), (0, 0))
                    pygame.display.flip()
                    for event in pygame.event.get():
                        if event.type == pygame.QUIT:
                            return
                        click = event.type == pygame.MOUSEBUTTONDOWN and event.button == 1
                        if ((click and source_button.collidepoint(event.pos))
                                or (event.type == pygame.KEYDOWN and event.key == pygame.K_c)):
                            if webcam is not None:
                                webcam.release()
                                webcam = None
                            use_pc = not use_pc
                            source_error = False
                            scan_started_at = None
                            stock_pending = False
                            alert.acknowledged = False
                            persistence = PersistentDetections()
                            samples.clear()
                            ticks.clear()
                            source_frames = 0
                            if link:
                                link.submit(factory.night, True, -1, 0, 0)
                            continue
                        if click:
                            if not use_pc and scan_button.collidepoint(event.pos):
                                scan_started_at = None if scanning else perf_counter()
                                next_scene_render = 0.
                            elif continue_button.collidepoint(event.pos):
                                alert.resume(perf_counter())
                        if event.type != pygame.KEYDOWN:
                            continue
                        if event.key == pygame.K_ESCAPE:
                            return
                        if event.key == pygame.K_m:
                            auto = not auto
                        if event.key == pygame.K_SPACE:
                            auto = False
                        if event.key == pygame.K_f:
                            stock_pending = False
                            factory.toggle_effect("fire")
                        if event.key == pygame.K_s:
                            stock_pending = False
                            factory.toggle_effect("smoke")
                        if event.key == pygame.K_g:
                            stock_pending = False
                            if factory.stock_incident:
                                factory.end_stock_incident()
                            else:
                                factory.start_stock_incident()
                            next_scene_render = 0.
                        if event.key == pygame.K_v:
                            external_camera = "overview" if external_camera == "follow" else "follow"
                            next_scene_render = 0
                        if event.key in (pygame.K_r, pygame.K_RETURN):
                            alert.resume(perf_counter())
                    keys = pygame.key.get_pressed()
                    forward = keys[pygame.K_z] or keys[pygame.K_w] or keys[pygame.K_UP]
                    left = keys[pygame.K_q] or keys[pygame.K_a] or keys[pygame.K_LEFT]
                    right = keys[pygame.K_d] or keys[pygame.K_RIGHT]
                    turn = TURN_SPEED * (int(left) - int(right))
                    now = perf_counter()
                    steps = max(1, min(48, round((now - last_tick) / STEP)))
                    last_tick = now
                if use_pc and webcam is None:
                    continue
                if not auto or turn:
                    factory.target_yaw = None
                if alert.active or not factory.night:
                    speed, turn = 0., 0.
                elif auto and not turn:
                    speed, turn = factory.patrol_command(distance)
                else:
                    speed = PATROL_SPEED if forward and not turn and not blocked else 0.
                if link:
                    linear = round(speed / PATROL_SPEED * 100)
                    rotation = round(turn / TURN_SPEED * 100)
                    wheels = (linear - rotation, linear + rotation)
                    link.submit(factory.night, alert.active, -1 if args.wokwi_sensor else round(distance * 100),
                                *wheels)
                    if reply[:2] != wheels or reply[3] != "PATROL":
                        speed, turn = 0., 0.
                if patrol_started_at is None and speed > 0:
                    patrol_started_at = factory.sim_time
                factory.move(speed, turn, steps)
    finally:
        if webcam is not None:
            webcam.release()
        if link:
            link.close()
        if telemetry:
            telemetry.close()
        p.disconnect(client)
        if pygame is not None:
            pygame.display.quit()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--webcam", nargs="?", type=int, const=0, metavar="INDEX",
                        help="Utiliser la webcam PC pour YOLO (0 par defaut, touche C pour basculer)")
    parser.add_argument("--fire-photo", type=Path, help="Texture PNG/JPEG optionnelle pour le feu")
    parser.add_argument("--image", type=Path, help="Vérifie YOLO sur une image, sans PyBullet")
    parser.add_argument("--conf", type=float, default=.55, help="Seuil de confiance YOLO (0.55 par defaut)")
    parser.add_argument("--device", choices=("auto", "cuda", "cpu"), default="auto",
                        help="Accélérateur YOLO. Auto privilégie CUDA.")
    parser.add_argument("--renderer", choices=("tiny", "opengl"), default="tiny",
                        help="Rendu PyBullet. OpenGL ouvre aussi la fenêtre native.")
    parser.add_argument("--fire-at", type=int, default=0,
                        help="Image à laquelle faire apparaître le feu (0 = commande F)")
    parser.add_argument("--smoke-at", type=int, default=0,
                        help="Image à laquelle faire apparaître la fumée (0 = commande S)")
    parser.add_argument("--stock-at", type=float, default=1.25,
                        help="Temps simulé avant le départ de feu au rayon (0 = commande G)")
    parser.add_argument("--esp", help="Port ESP32, par exemple rfc2217://127.0.0.1:4000")
    parser.add_argument("--wokwi-sensor", action="store_true",
                        help="Utilise le curseur du HC-SR04 Wokwi au lieu de sa distance PyBullet")
    parser.add_argument("--night-after", type=float, help="Secondes simulées avant la nuit")
    parser.add_argument("--mqtt-host", help="Hôte du broker MQTT")
    parser.add_argument("--mqtt-port", type=int, default=1883)
    parser.add_argument("--frames", type=int, default=0, help="Nombre d'images en mode sans fenêtre")
    parser.add_argument("--output", type=Path, help="Capture du dernier rendu en mode --frames")
    args = parser.parse_args()
    if args.webcam is not None and (args.webcam < 0 or args.image):
        parser.error("--webcam exige un index positif ou nul et exclut --image")
    if args.night_after is None:
        args.night_after = 3. if args.esp else 0.
    if not 0 < args.conf < 1 or min(args.frames, args.fire_at, args.smoke_at) < 0:
        parser.error("--conf doit être entre 0 et 1 ; les compteurs d'images doivent être positifs ou nuls")
    if not math.isfinite(args.stock_at) or args.stock_at < 0:
        parser.error("--stock-at doit être un temps fini positif ou nul")
    if not math.isfinite(args.night_after) or args.night_after < 0:
        parser.error("--night-after doit être un temps fini positif ou nul")
    if args.wokwi_sensor and not args.esp:
        parser.error("--wokwi-sensor nécessite --esp")
    if args.output and not args.frames:
        parser.error("--output nécessite --frames")
    detector = FireDetector(args.conf, args.device)
    if args.image:
        frame = cv2.imread(str(args.image))
        if frame is None:
            parser.error(f"Image illisible : {args.image}")
        print([(detector.names[i], round(s, 3)) for _, i, s in detector.detect(frame)])
    else:
        run_demo(args, detector)


if __name__ == "__main__":
    main()
