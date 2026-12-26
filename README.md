# EdgeGuard-AI-
AI-powered autonomous surveillance robot for industrial environments, featuring fire and smoke detection with YOLOv8n, obstacle avoidance, MQTT communication, ESP32 integration and 3D simulation using PyBullet.

## Run the 3D simulation

From the repository root, run the following commands in a Python virtual environment.

```bash
python -m pip install -r requirements-robot.txt -r yolo/requirements.txt pygame pybullet
python edgeguard_3d.py --device cpu --stock-at 0
```

Press **G** to trigger a shelf fire or **V** to change the view. The camera sweep button scans 45 degrees to either side. Omit `--stock-at 0` to trigger the incident automatically.

The standalone demo uses PyBullet for navigation and the included ONNX model for fire and smoke detection. For ESP32 simulation over RFC2217 and MQTT telemetry, see the [Wokwi setup guide](EDGEGUARD_WOKWI.md).

The Raspberry Pi prototype supports forward motion and stopping. Autonomous turns and camera sweeping are currently simulation features.
