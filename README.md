# AutoMobilS

Camera-based RC car control on a Raspberry Pi. A webcam streams video to the Pi, which runs
YOLO object detection (mainly traffic lights) and drives the car's steering servo and ESC
through a PCA9685 PWM board. A web cockpit shows the annotated video stream and allows
manual WASD control.

## Start using all cores

```bash
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 python3 main.py
```

Then open `http://<PI-IP>:5000` in a browser.

## Project structure

```
main.py                      Entry point: wires hardware, vision and web server together
automobils/
  config.py                  All tunable constants (PWM timing, channels, YOLO, camera, server)
  hardware/pwm.py            PCA9685 driver: sends RC pulses in µs
  control/state.py           CarState dataclass (shared runtime state)
  control/controller.py      CarController: throttle/steering -> pulses, emergency stop,
                             heartbeat watchdog, timed drive, traffic light auto stop
  vision/camera.py           Threaded webcam capture
  vision/detector.py         YOLOv4-tiny detector (OpenCV DNN) returning Detection objects
  vision/coco.py             COCO class names
  vision/drawing.py          Bounding box / FPS overlays
  vision/pipeline.py         Detection loop + MJPEG stream of annotated frames
  web/app.py                 Flask routes
  web/templates/index.html   Cockpit page
  web/static/                Cockpit CSS and JavaScript
```

Model files (`yolov4-tiny.cfg`, `yolov4-tiny.weights`) are expected in the project root.

## Dependencies

- Python 3, NumPy, Flask
- OpenCV **4.x** (`cv2`) with DNN module — OpenCV 5 removed `readNetFromDarknet`, which YOLOv4-tiny needs
- `adafruit-circuitpython-pca9685` and `adafruit-blinka` (for `board` / `busio`)
