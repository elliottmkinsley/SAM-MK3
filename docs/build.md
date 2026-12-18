# Running the S.A.M. software

[Project overview](../README.md) · [Controller](../WebApp) · [Desktop tools](../GUI) · [Firmware](../firmware)

Run the commands below from the repository root. The practice controller and offline checks work without any boards connected.

## Practice controller

The browser app uses native JavaScript modules. Serve the WebApp directory over HTTP so the browser can load them.

```sh
python -m http.server 8000 --bind 127.0.0.1 --directory WebApp
```

Open [practice mode on localhost](http://127.0.0.1:8000/?mock=1) and choose **Connect**. The connection label should say **Practice robot**. Leave the query parameter in the URL for hardware-free testing. The mock stores changes in memory until you reconnect.

Node.js 22 can test the packet parser and mock device without a browser or any npm packages.

```sh
node --test tests/controller.test.mjs
```

The checks cover checksum errors, fragmented replies and attempts to switch gaits while moving.

## Desktop tools

I tested the Python checks with Python 3.13. Create and activate a virtual environment, then install the [desktop dependencies](../GUI/requirements.txt).

```sh
python -m pip install -r GUI/requirements.txt
python tests/test_gait.py
python GUI/GUI.py
```

The last command opens the original Matplotlib leg editor. The [DXF](../GUI/Leg_Kinematics.dxf) contains the ten line segments used by the solver. You can inspect the linkage and draw paths offline. Leave **Live Preview** off. It speaks an earlier serial protocol.

For the current controller, [Walk Studio](../GUI/walk_studio.py) handles Bluetooth or USB. It scans for nearby hardware and can reconnect automatically. Its **Advanced** button opens the USB calibration tool. Only launch it when you intend to work with a real robot.

```sh
python GUI/walk_studio.py
```

## Firmware builds

These builds used Arduino CLI 1.3.1 with the following installed packages.

| Board | Board package | Libraries |
| --- | --- | --- |
| Uno | Arduino AVR Boards 1.8.6 | Servo 1.3.0 |
| Nano 33 BLE Sense Rev2 | Arduino Mbed OS Nano Boards 4.4.1 | ArduinoBLE 2.1.1 and Arduino_BMI270_BMM150 1.2.4 |

If your board packages or libraries are missing, install them with the Arduino IDE managers or these CLI commands.

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.6 arduino:mbed_nano@4.4.1
arduino-cli lib install Servo@1.3.0 ArduinoBLE@2.1.1 Arduino_BMI270_BMM150@1.2.4
```

These commands compile each sketch without uploading it.

```sh
arduino-cli compile --fqbn arduino:avr:uno firmware/Uno/main
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble firmware/Nano/nano_demo
```

The [Nicla camera program](../firmware/Nicla/main.py) runs under OpenMV MicroPython on the Nicla Vision. It uses the camera, board-specific UART and onboard time-of-flight sensor. The latter requires the `vl53l1x` module. Open the script in OpenMV IDE and review the configuration before saving it to the board as `main.py`. Check the sensor startup message. The camera can still track a target when the range sensor is unavailable, but the distance-based stop will be missing. A desktop Python syntax check can’t validate the board APIs.

## What the links carry

| Link | Format |
| --- | --- |
| Nicla to Nano | UART at 57,600 baud. Six bytes carry the marker, tracking status, centroid coordinates, apparent size and close-range flag. |
| Nano to Nicla | The return channel sets the eye LED during demos. |
| Nano to Uno | UART at 250,000 baud. A marker precedes eight 32-bit leg angles and a one-byte neck target. |
| Controller to Nano | USB or Bluetooth LE. Each packet carries a marker, type, payload length, payload and checksum. The browser handles notifications in chunks of up to 20 bytes. |

Use the three firmware programs from the same revision. Older builds used different packet lengths. The [browser protocol](../WebApp/protocol.js) and [desktop client](../GUI/nano_tune_client.py) implement the same controller framing.

## Balance checks on a computer

The host harness compiles the Nano’s gait, LED and demo routines against stubbed hardware. Use a C++17 compiler and the Python environment above. These examples use a POSIX shell.

```sh
mkdir -p build
g++ -std=c++17 -O1 -I firmware/Nano/nano_demo -I tests/balance -include Arduino.h tests/balance/check.cpp -o build/check
./build/check
python tests/balance/recorder_test.py ./build/check
```

In PowerShell, create the directory with `New-Item -ItemType Directory -Force build`, use `build/check.exe` as the compiler output, then run `./build/check.exe` and pass the same path to the recorder test.

The recorder test decodes synthetic packets into temporary CSV files and generates charts. A ten-second hold in this test describes a simulated run. The harness doesn’t measure foot contact, backlash, joint position or performance on a floor.

## Before connecting hardware

The servo directions, travel limits and startup poses are specific to my linkage. Verify them against the actual assembly with the drives disconnected. A saved startup program can make the robot move when it powers on. Keep the mechanism supported and an independent power cutoff within reach during bench work.

For physical control, open the WebApp without `?mock=1` in a Web Bluetooth browser on a secure origin. I use Bluefy on iPad. Select **Connect** and choose **Automoton**. Return to **Stand** before switching gaits. The Nano can continue a programmed routine or vision tracking after a Bluetooth disconnect, so closing the browser is an unreliable way to stop it.
