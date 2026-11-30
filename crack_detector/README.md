# ROS 2 crack detector

ROS 2 Jazzy package for a Raspberry Pi CSI camera and the supplied YOLO11n `weights.pt`. The model has one detection class: `crack`. The launch file uses the matching NCNN CPU export (`weights_ncnn_model`) at 416px for lower latency; the original PyTorch model is retained as the export source and fallback.

The launch file starts three nodes:

- `rpicam_camera` reads MJPEG from `rpicam-vid` and publishes `/camera/image_raw`.
- `crack_detector` publishes annotated frames on `/crack_detector/image_annotated`, JSON detections on `/crack_detector/detections`, and saves padded crack crops under `~/crack_records/YYYY-MM-DD/`.
- `robot_bridge` connects to the ESP32 on `/dev/serial0` at 115200 baud, stores sessions and images under `~/robot_data/`, and sends pose-tagged detection results back to the ESP32.

The detector saves at most one set of crops every five seconds while cracks remain visible. Adjust `save_interval_sec` to change this interval; set it to `0.0` to save crops from every detected frame.

## Build and run on the Raspberry Pi

Copy this package into a ROS 2 workspace, then install the Python runtime dependencies for the same Python interpreter used by ROS. On Raspberry Pi OS Trixie, Debian provides ARM64 `python3-torch` and `python3-torchvision`; use those system packages with the ROS Python packages to avoid replacing `rclpy`/`cv_bridge` dependencies with a separate Python environment.

```bash
sudo apt install ros-jazzy-cv-bridge colcon python3-colcon-ros \
  python3-colcon-package-selection python3-colcon-package-information \
  python3-colcon-python-setup-py \
  python3-opencv python3-numpy python3-torch python3-torchvision \
  python3-pil python3-yaml python3-matplotlib python3-requests \
  python3-scipy python3-psutil python3-serial
```

Install only the Ultralytics Python package. `--no-deps` is important here: it keeps pip from replacing Debian's CPU PyTorch with large CUDA/NVIDIA wheels. Debian Trixie provides ARM64 `python3-torch` and `python3-torchvision` packages.

```bash
python3 -m pip install --break-system-packages --no-deps --no-cache-dir ultralytics==8.4.55 ultralytics-thop
python3 -m pip install --break-system-packages --no-deps --no-cache-dir ncnn==1.0.20260526 pnnx==20260526
python3 -m pip install --break-system-packages --no-cache-dir polars
```

Copy this package directory to `~/ros2_ws/src/crack_detector`, then build and launch:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch crack_detector crack_detection.launch.py
```

The package includes both `weights.pt` and its NCNN export; no separate model download is needed. `rpicam-vid` must be installed and able to use the CSI camera. Run `rpicam-hello --list-cameras` first if the camera node cannot start.

The camera publisher and detector both keep the stream current: `rpicam-vid` flushes each frame, buffered JPEGs and unprocessed ROS images are dropped when a stage falls behind, and the annotated preview is reduced to 640px wide to cut viewer/network load. A slower inference rate therefore skips frames instead of building a display delay. `inference_size`, `preview_width`, and `confidence_threshold` can be changed in the launch file. Preview annotated detections from another terminal with:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run image_tools showimage --ros-args --remap image:=/crack_detector/image_annotated
```

## ESP32 UART bridge

The bridge implements `tai_lieu_lap_trinh_pi4_giao_tiep_esp32.md`: UART2 framing (`0xAA`, length, type, payload, CRC-8/ATM), 115200 baud, heartbeat, pose updates, session synchronization, manual snapshots, LED commands, and AI result reporting. Pi GPIO14/TX (physical pin 8) connects to ESP32 RX2/GPIO16; Pi GPIO15/RX (pin 10) connects to ESP32 TX2/GPIO17; connect grounds. Both sides use 3.3 V logic. Disable the Pi serial login console and enable the hardware UART before use.

Session records are stored in `~/robot_data/sessions.json` and one directory per session code. Each record has a JPEG and JSON metadata with confidence, timestamp, and the latest ESP32 pose. When the UART is absent, the bridge keeps retrying while camera detection continues. It publishes status/session/pose JSON on `/robot/uart_status`, `/robot/session`, and `/robot/pose`; publish `std_msgs/msg/UInt8` values from 0 to 100 on `/robot/led_brightness` to command the ESP32 LED.

The UART firmware buffer must allow 96-byte payloads: an eight-session `SESS_LIST` is 89 bytes. Reflash the ESP32 firmware after applying the matching `PI_MAX_PAYLOAD` update in `PiTask.ino`.

To run the camera, detector, and UART bridge automatically at boot on the Pi, install the supplied systemd unit after building the workspace:

```bash
sudo cp ~/ros2_ws/src/crack_detector/systemd/crack-detection.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now crack-detection.service
sudo systemctl status crack-detection.service
```

View service logs with `journalctl -u crack-detection.service -f`.

## Useful parameters

Run the detector with an already-published image topic:

```bash
ros2 run crack_detector crack_detector --ros-args \
  -p image_topic:=/camera/image_raw \
  -p model_path:=/path/to/weights_ncnn_model \
  -p inference_size:=416 \
  -p confidence_threshold:=0.60 \
  -p save_interval_sec:=5.0 \
  -p output_dir:=/home/robot/crack_records
```

The camera publisher can also run on its own:

```bash
ros2 run crack_detector rpicam_camera
```
