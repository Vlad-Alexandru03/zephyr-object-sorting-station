# Zephyr Object Sorting Station

I built a small conveyor that sorts 3D-printed boxes and tape rolls. One
Arduino UNO Q runs Zephyr on its STM32 and stops the belt when the ultrasonic
sensor sees a part. A phone sends images over Wi-Fi to a second UNO Q (Qbot),
which runs YOLO on Debian. Once the belt has stopped, the PC reads a fresh
detection and sends the SO-101 arm to the pickup and bin poses I taught for
that object.

https://github.com/user-attachments/assets/12c19b4e-089d-445a-a503-6fe338bee8bd

The 93-second demo shows one full cycle. [Download the video](docs/demo.mp4).

I use the fixed pickup for the demo because the gripper can go straight to a
taught pose once the part has stopped within reach. The camera identifies the
part and the label selects its bin. The arm returns to observation before the
belt starts again. [Fixed-position setup](docs/fixed-position-sorting.md).

I also tried using the camera to measure the part's position and angle. That
setup needs more calibration and a fixed camera mount.
[Camera-guided pickup notes](docs/camera-guided-pickup.md).

The hardware connections are in the [wiring guide](docs/wiring.md).

## Run the station

Set up both UNO Q boards and teach the arm waypoints first. The sorter needs a
YOLO checkpoint on Qbot and a local `station.json` with the poses for your rig.
Start live capture on the phone and keep the camera page in the foreground.
From the Windows workspace that contains this checkout and `.so101-venv`, start
the launcher.

```powershell
& .\.so101-venv\Scripts\python.exe -B .\zephyr-object-sorting-station\tools\station_launcher.py
```

Press **Start** in the launcher to run continuously. The launcher shows the
sorter's output. Its **Stop** button asks the sorter to stop the belt and shut
down. [Open the launcher](http://127.0.0.1:8766/).

The dashboard shows the inspection image, encoder speed, destination bin, and
recent activity while the sorter is running. [Open the dashboard](http://127.0.0.1:8767/).

`--arm-port`, `--adb` and `--roi` override the defaults. The ROI has to match
the pickup pose you taught, otherwise the detection gets filtered out and the
run stops with "Camera found 0".

## ESP32 camera

This was the first camera I used, before the phone. The ESP32-S3 with an
OV3660 takes a 2048 x 1536 JPEG when you press BOOT, reconnects to Wi-Fi, and
posts it to Qbot.

Apply `patches/zephyr-camera-jpeg.patch` to a fresh Zephyr checkout at the
revision in `west.yml`. It adds the DMA support the camera app needs. Build
`firmware/vision` for `esp32s3_eye/esp32s3/procpu`. Set `QBOT_IP` in
`firmware/vision/src/main.c` to the IP of the UNO Q before you build.

Copy `tools/vision_server.py` and `tools/detect_snapshot.py` to the same
directory on the UNO Q. The server needs PyTorch, torchvision and Pillow, and I
ran it with pyserial and `djpeg` installed:

```sh
python vision_server.py --matrix-port /dev/ttyHS1 --jpeg-checker djpeg
```

Connect the ESP32 to Wi-Fi once after boot. Press BOOT for a photo, then open
`http://<UNO-Q-IP>:8000/latest.jpg`.

## Matrix firmware

`firmware/unoq-matrix` runs on the STM32 side of a UNO Q. It reads detection
labels from the vision server over UART at 115200 baud and scrolls them across
the LED matrix.

Build it in the separate UNO Q west workspace. I tested that Zephyr checkout at
commit `270ee49bd8fe412446d862a56aae16a0e245104d`. It has the `zephyr,display`
node the board needs, which the camera workspace does not.

From the UNO Q workspace, with this repo in
`..\Personal_Project\zephyr-object-sorting-station`:

```powershell
& .\.venv\Scripts\west.exe build -b arduino_uno_q/stm32u585xx -d .\build-unoq-matrix-repo ..\Personal_Project\zephyr-object-sorting-station\firmware\unoq-matrix
```

## UNO Q conveyor firmware

Build `firmware/unoq-conveyor` in the UNO Q workspace with the same
`arduino_uno_q/stm32u585xx` target. Flash it to the conveyor UNO Q. The other
UNO Q can keep running the matrix firmware and the vision server.

```powershell
& .\.venv\Scripts\west.exe build -b arduino_uno_q/stm32u585xx -d .\build-unoq-conveyor ..\Personal_Project\zephyr-object-sorting-station\firmware\unoq-conveyor
```

I wired the conveyor UNO Q as follows.

- L298N channel B: ENB on D3 for the PWM, IN3 on D6, IN4 on D7.
- Potentiometer: the wiper on A0, the outer terminals on 3V3 and GND.
- Optical encoder: 3V3 and GND, and D0 on D2.
- HC-SR04: 5V and GND, TRIG on D8, and ECHO on D9 through a divider, 2.2 kΩ
  from ECHO to D9 and 3.3 kΩ from D9 to GND.

Connect the UNO Q and L298N grounds, and take the ENB jumper off when you drive
it from D3. Leave the motor power off for the first input checks.

The firmware reports knob voltage, distance, encoder count, and PWM duty to
Linux over `/dev/ttyHS1` at 115200 baud. The motor stays off until the knob
reaches zero after boot. In the basic conveyor build, the knob sets 0–50% PWM and
a valid distance under 100 mm stops the belt. The sorter uses the separate
station build and the launcher sets its stop threshold to 45 mm. The sensor
reports `-1` when it gets no echo.

### Motor step test

Build this separately from the normal firmware:

```powershell
& .\.venv\Scripts\west.exe build -b arduino_uno_q/stm32u585xx -d .\build-unoq-conveyor-step ..\Personal_Project\zephyr-object-sorting-station\firmware\unoq-conveyor -- -DUNOQ_STEP_TEST=ON
```

It runs 35% PWM for five seconds and then 60% for five seconds. Use a supply
rated for the motor and keep the belt clear. Turn the knob fully down and then
fully up to start. Turning it back down, or holding something within 100 mm,
aborts the run. Restart the MCU for another go.

Record the UART from the conveyor UNO Q's Linux terminal before you touch the
knob. The Arduino router uses the same UART, so stop it while recording and
start it again afterwards.

```bash
(
    sudo systemctl stop arduino-router || exit 1
    trap 'sudo systemctl start arduino-router' EXIT
    stty -F /dev/ttyHS1 raw 115200 -crtscts
    timeout 45s cat /dev/ttyHS1 | tee ~/unoq-step.log
)
```

Copy `unoq-step.log` over to the PC and run the plotter with the number of slots
on your encoder disk:

```powershell
& .\.zephyr-venv\Scripts\python.exe .\zephyr-object-sorting-station\tools\plot_motor_step.py --log .\unoq-step.log --pulses-per-rev 20 --output .\unoq-motor-step
```

For the automatic 60% to 90% test there is a separate image:

```powershell
& .\.venv\Scripts\west.exe build -b arduino_uno_q/stm32u585xx -d .\build-unoq-conveyor-auto-step ..\Personal_Project\zephyr-object-sorting-station\firmware\unoq-conveyor -- -DUNOQ_AUTO_STEP_TEST=ON
```

This one starts five seconds after boot by itself and holds each duty for ten
seconds. The knob and the ultrasonic sensor are ignored. Switch the L298N supply
off if you need to stop it early. It gives up before stepping up if the encoder
saw no pulses in the last second at 60%. The same recorder and plotter work for
both test modes.

### Speed control

[docs/motor-pi-tuning.md](docs/motor-pi-tuning.md) has the gain calculation, the
backward-Euler update and the control loop.

Build the PI controller in its own directory:

```powershell
& .\.venv\Scripts\west.exe build -b arduino_uno_q/stm32u585xx -d .\build-unoq-conveyor-pi ..\Personal_Project\zephyr-object-sorting-station\firmware\unoq-conveyor -- -DUNOQ_SPEED_PI=ON
```

Turn the knob fully down after boot. Above the stop position it asks for
105-120 RPM. The controller measures speed over about 500 ms with a 20-slot
disk, adds a PI correction on top of the duty I worked out from the step tests,
and caps the PWM at 90%. The gains are 0.234 PWM points per RPM and 0.635 PWM
points per RPM-second. If the ultrasonic sensor sees something within 100 mm it
overrides the controller. If the encoder stops giving pulses, turn the knob to
zero before trying again.
