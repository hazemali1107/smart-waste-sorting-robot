# Smart Waste Sorting Robot

<img src="docs/sorting-sequence.gif" alt="Animated illustration: the ESP32-CAM identifies a can and a bottle, and the servo directs them into the left and right compartments" width="960">

*Illustration of the sorting logic, not a recording of the build.*

![ESP32-CAM](https://img.shields.io/badge/Hardware-ESP32--CAM-195D50) ![Arduino](https://img.shields.io/badge/Firmware-Arduino-195D50) ![Edge Impulse](https://img.shields.io/badge/Model-Edge%20Impulse-195D50) ![C++](https://img.shields.io/badge/Language-C%2B%2B-A56A24)

## About

This course project pairs an ESP32-CAM with an Edge Impulse image classifier and an MG995 servo. When the firmware confirms a class across three frames, it directs cans to the left and plastic to the right, then returns the servo to its saved centre. AIP Team built the project for Introduction to Computer Vision and Robotics 2027 at the Faculty of Artificial Intelligence, Kafrelsheikh University.

[How it works](#how-it-works) · [Hardware & wiring](#hardware-and-wiring) · [Firmware & setup](#firmware-and-setup) · [Media](#media) · [Cost sheet](#components-and-cost)

## How it works

<img src="docs/sort-flow.svg" alt="Capture a frame, classify can, plastic or none, confirm the same valid class in three frames, turn 45 degrees, then return to the saved centre" width="880">

1. The camera captures a frame and resizes it for the **96 × 96 RGB** Edge Impulse int8 classifier.
2. The firmware confirms a result only when `can` or `plastic` is the top label at **0.65 confidence or higher** in three consecutive frames. `none` never triggers a sort.
3. The servo aims **45° left for a can** or **45° right for plastic**, then returns to the centre saved in flash. The firmware waits for two frames with no detection, or a 10-second timeout, before accepting another item.

<details>
<summary>See the servo calibration sweep</summary>

<img src="docs/servo-sweep.svg" alt="Illustration of the serial sweep command: left 45 degrees, back to centre, right 45 degrees, back to centre" width="500">

This illustrates the `s` calibration command. A normal sort moves in only the direction selected for that item.

</details>

## Hardware and wiring

| Part | Role |
| --- | --- |
| AI Thinker ESP32-CAM | Captures frames and runs the classifier |
| MG995 servo | Moves the sorting mechanism |
| FTDI USB-to-serial adapter | Uploads the Arduino sketch and provides serial access |
| Three-cell pack, switch and buck converter | Intended supply path; cell type not confirmed |
| Breadboard, jumper wires and 470 µF capacitor | Distribute power and help smooth the 5 V rail |

| Servo lead | Connection |
| --- | --- |
| Signal | ESP32-CAM `GPIO 13` |
| Power | Buck converter's regulated `5 V` output, not the ESP32-CAM `3.3 V` pin |
| Ground | Common `GND` shared by the servo, ESP32-CAM and buck converter |

[Top-down PDF](docs/wiring-top-down.pdf) · [3D PDF](docs/wiring-3d.pdf) · [3D preview](docs/wiring-3d.png)

> Reference drawings only: verify the actual cells and buck converter before powering the circuit, and never connect the FTDI and buck 5 V outputs to the rail at the same time.

<a href="docs/wiring-top-down.pdf"><img src="docs/wiring-top-down.png" alt="Top-down wiring reference with Arabic labels for the power supply, ESP32-CAM, servo and FTDI adapter" width="530"></a>

<img src="docs/servo-signal.svg" alt="Signal path illustration: the orange lead runs from ESP32-CAM GPIO 13 to the MG995 signal input" width="690">

## Firmware and setup

### Inside the firmware

The servo uses GPIO 13. The sketch offsets a nominal 90° by 45° to get its default centre, then loads the saved calibration at startup. Positive turns go left and negative turns go right.

```cpp
#define SERVO_PIN 13

// Default center (used only if nothing has been saved yet).
static const int MAIN_CENTER_ANGLE = 90;
static const int CENTER_OFFSET_DEG = 45;
static const int DEFAULT_CENTER    = MAIN_CENTER_ANGLE + CENTER_OFFSET_DEG;  // 135

// The real center: loaded from flash at boot, changed with the k key.
static int CENTER_ANGLE = DEFAULT_CENTER;

// Relative turns from the center. Positive = LEFT, negative = RIGHT.
static const int CAN_TURN_DEG     =  45;
static const int PLASTIC_TURN_DEG = -45;
```

[Open the full sketch](firmware/waste_detection_sorter/waste_detection_sorter.ino)

### Repository map

```text
smart-waste-sorting-robot/
├── .gitignore
├── README.md
├── firmware/
│   └── waste_detection_sorter/
│       └── waste_detection_sorter.ino
└── docs/
    ├── components-and-cost.md
    ├── components-and-cost.pdf
    ├── media/
    │   ├── build-1.jpg
    │   ├── build-2.jpg
    │   ├── build-3.jpg
    │   ├── drink-can.gif
    │   ├── drink-can.mp4
    │   ├── plastic-bottle.gif
    │   └── plastic-bottle.mp4
    ├── project-banner.svg
    ├── README.md
    ├── servo-signal.svg
    ├── servo-sweep.svg
    ├── setup.md
    ├── sort-flow.svg
    ├── sorting-sequence.gif
    ├── wiring-3d.pdf
    ├── wiring-3d.png
    ├── wiring-top-down.pdf
    └── wiring-top-down.png
```

### Build and run

1. Open [`waste_detection_sorter.ino`](firmware/waste_detection_sorter/waste_detection_sorter.ino) in Arduino IDE. Install the Espressif ESP32 board package and the Edge Impulse Arduino export `waste_detection_inferencing` **v1.0.5**; the sketch includes `waste_detection_inferencing.h`.
2. Select the board settings below and compile. Use the FTDI adapter to upload in the ESP32-CAM's serial bootloader mode, then restart the board in normal boot mode.
3. Open Serial Monitor at **115200 baud**. Set and save the servo centre before running the sorter. The log shows label scores, confirmation state and the running sort counts.

Step-by-step setup and troubleshooting: [docs/setup.md](docs/setup.md).
The sketch and the Edge Impulse model files are in [firmware/](firmware/README.md).

<details>
<summary>Arduino IDE settings</summary>

| Setting | Value |
| --- | --- |
| Board | AI Thinker ESP32-CAM |
| PSRAM | Enabled (required) |
| Partition scheme | Huge APP (3 MB No OTA / 1 MB SPIFFS) |
| ESP32 core | esp32 by Espressif 2.0.17 |

</details>

<details>
<summary>Serial calibration keys</summary>

| Key | Action |
| --- | --- |
| `c` | Move to the saved centre |
| `+` / `-` | Nudge the angle by one degree |
| `k` | Save the current angle as the centre |
| `d` | Restore and save the default centre (135°) |
| `l` / `r` | Try a left or right turn |
| `s` | Try both turns, returning to centre after each |

The firmware warns when the saved centre is outside 45°–135° because a turn may be clipped.

</details>

<details>
<summary>What the serial log is telling you</summary>

| State | What the firmware is doing |
| --- | --- |
| `idle` | Waiting for a valid top label |
| `confirming` | Counting consecutive frames with the same valid top label |
| `waiting-empty` | Waiting to rearm after a sort |

The scores on each line are the model's confidence for that frame. The can and plastic counters increase when the firmware confirms a sort; they do not measure whether the item physically landed in the bin.

</details>

## Media

Footage and photos from the working prototype. Each loop is trimmed to a single sort, and the full clip is linked underneath.

<table>
<tr>
<td align="center"><img src="docs/media/plastic-bottle.gif" alt="A plastic bottle standing on the gate of the cardboard sorter, then dropping out of view as the gate tilts" width="300"></td>
<td align="center"><img src="docs/media/drink-can.gif" alt="A soft drink can standing on the gate of the cardboard sorter, then the gate tips right and the can is sorted to the right" width="300"></td>
</tr>
<tr>
<td align="center">A plastic bottle stands on the gate. As the gate tilts, the bottle drops out of view.<br><a href="docs/media/plastic-bottle.mp4">Full clip (MP4)</a></td>
<td align="center">A soft drink can stands on the gate. As the gate tips right, the can is sorted to the right.<br><a href="docs/media/drink-can.mp4">Full clip (MP4)</a></td>
</tr>
</table>

### Build photos

<table>
<tr>
<td><img src="docs/media/build-1.jpg" alt="Looking down into the cardboard sorter: the black chute flap and the servo mounted at the front of the box" width="250"></td>
<td><img src="docs/media/build-2.jpg" alt="The ESP32-CAM camera board mounted on top of a wooden post, with jumper leads running down to the breadboard" width="250"></td>
<td><img src="docs/media/build-3.jpg" alt="Breadboard and ESP32 board wired on the wooden post, with a three-cell battery holder below them" width="250"></td>
</tr>
<tr>
<td>Inside the box: the chute flap and the servo mounted at the front.</td>
<td>The ESP32-CAM on its wooden post above the chute.</td>
<td>Breadboard, ESP32 board and the battery holder on the same post.</td>
</tr>
</table>

<details>
<summary>Open the angled 3D wiring view</summary>

<a href="docs/wiring-3d.pdf"><img src="docs/wiring-3d.png" alt="Angled 3D wiring reference with Arabic part labels" width="490"></a>

</details>

## Components and cost

**1,825.00 EGP recorded total.** [Print-ready cost sheet (PDF)](docs/components-and-cost.pdf) · [Itemised table](docs/components-and-cost.md)

## Team

- [@Febronia404](https://github.com/Febronia404)
- [@hazemali1107](https://github.com/hazemali1107)
- [@Med7atSH](https://github.com/Med7atSH)
- [@karimelawadi](https://github.com/karimelawadi)
- [@KhaledMagdy-1](https://github.com/KhaledMagdy-1)
- [@nada9902](https://github.com/nada9902)
- [@abdelrahman26695](https://github.com/abdelrahman26695)
- [@MA-Z-EN-01](https://github.com/MA-Z-EN-01)
- [@basmala789](https://github.com/basmala789)
- [@gomanakhaled10-dotcom](https://github.com/gomanakhaled10-dotcom)
- [@Hisham11635](https://github.com/Hisham11635)
- [@ganna-abdelfattah-hasanin488-create](https://github.com/ganna-abdelfattah-hasanin488-create)
- [@jaanahe27-prog](https://github.com/jaanahe27-prog)
- [@AhmedMohamedalfdaly](https://github.com/AhmedMohamedalfdaly)
- [@ahmadali777-aae](https://github.com/ahmadali777-aae)
- [@hossammohamedabdelhamhed-create](https://github.com/hossammohamedabdelhamhed-create)

