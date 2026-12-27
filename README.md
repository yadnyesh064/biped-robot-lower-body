# Biped robot – 3D-printable lower body (MG90S servos, ESP8266)

A small humanoid **lower body**: two 7-servo legs, a pelvis, a waist mount and an electronics box
(for 2× ESP8266 NodeMCU and a gyro board). Everything is printable, parametric (Python CAD scripts included),
and comes with walking firmware for an ESP8266 NodeMCU.

> **Status: design + simulation. Nothing here has been built or tested on real hardware yet.**
> Read [Limitations](#limitations-please-read) before you print and buy parts.

![Walking animation](docs/video/demo.gif)

Video: [`docs/video/demo.mp4`](docs/video/demo.mp4) (10 s, 720×900).
The first 4 s is a turntable of the standing robot; the rest is two gait cycles in 2.5× slow motion.
It is **computed from the firmware's gait maths, not a recording of a real robot**.

## Pictures

| | |
|---|---|
| ![Single leg](docs/images/leg_views.png) | ![Full lower body](docs/images/full_body_views.png) |
| One leg, 3 views | Full lower body: front / side / back / 3-4 |
| ![Walking pose](docs/images/full_body_walking.png) | ![Electronics box](docs/images/electronics_box.png) |
| Walking pose (body tilt is not drawn in this still; it is in the video) | Electronics box: lid off / top / lid on |

![Box on robot](docs/images/box_on_robot.png)

## What is in this repository

```
models/stl/       STL files   (robot_lower_body/ 16 parts, electronics_box/ 2 print parts + 1 reference)
models/3mf/       3MF files   (same 18 print parts, millimetres, one part per file)
firmware/         leg_walker/leg_walker.ino  (Arduino sketch for ESP8266 NodeMCU)
cad/              Python scripts that generate every part + the gait tuning model
docs/             images and video used in this README
```

## Dimensions

| | |
|---|---|
| Standing height, sole → top of waist plate | 247.9 mm (about 276 mm with the box on top) |
| Pelvis width | 127.8 mm |
| Foot | 82.5 × 46 mm |
| Thigh / shin length | 70 mm / 70 mm |
| Leg spacing | 76 mm (6.2 mm gap between the legs) |
| Electronics box | 76.4 × 102.4 mm, 27 mm tall with lid |

## Leg joints (7 MG90S per leg)

| # | Joint | Motion |
|---|---|---|
| 1 | Hip | pitch (swing forward/back) |
| 2 | Thigh | yaw (turn the leg) |
| 3, 4 | Knee (two servos, one each side) | flexion |
| 5 | Ankle pitch | passive M3 pivot on one side, driven on the other |
| 6 | Ankle roll | side tilt |
| 7 | Toe | toe-off |

There is no hip-roll joint, so the body is shifted over the stance foot with the **ankle-roll** servos.

## Parts to print (18 files)

Each leg: `hip_block`, `thigh_upper`, `thigh_lower`, `shin`, `ankle_block`, `foot`, `toe_plate`.
Left = `L_*`, right = `R_*` (**already mirrored – do not mirror again**).
Body: `pelvis`, `waist_plate`. Box: `box_base`, `box_lid` (3MF) / `box_lid_print_orientation` (STL; the lid is already flipped to lie flat).
`box_lid_assembled.stl` is for reference only, do not print it.

Suggested settings: PETG or PLA+, 0.2 mm layers, 3 walls, 25 % infill. Print `thigh_upper` and `pelvis` with the open side up.
Servo pockets are 0.35 mm oversize and have 1.7 mm pilot holes for the servo screws.

| Part | Volume (cm³) |
|---|---|
| hip_block | 7.0 |
| thigh_upper | 8.5 |
| thigh_lower | 12.9 |
| shin | 21.3 |
| ankle_block | 9.9 |
| foot | 13.9 |
| toe_plate | 4.3 |
| pelvis | 18.9 |
| waist_plate | 4.4 |
| box_base | 55.5 |
| box_lid | 20.6 |

Both legs + pelvis + waist plate: 178.9 cm³ ≈ **100 g** at 25 % infill. Box: 76.1 cm³ ≈ **47 g** at 25 % infill.

## Bill of materials

| Qty | Item |
|---|---|
| 15 | MG90S servo (14 for the legs, 1 for the waist – the waist servo is **not driven by the included firmware**) |
| 1 | PCA9685 16-channel servo driver |
| 2 | ESP8266 NodeMCU (the firmware uses **one**; the second is spare space in the box) |
| 1 | MPU6050 gyro board (GY-521) (**not used by the firmware yet**) |
| 1 | 5–6 V BEC / supply, 5 A or more |
| 1 | 1000 µF capacitor across the servo supply |
| 8 | M3×12 screws + nuts (pelvis ↔ hip blocks) |
| 2 | M3 screw + nut (ankle pivots) |
| 4 | M3×10 screws + nuts (box ↔ waist plate) |
| 4 | M3×12 screws (lid) |
| 4 | M3 screws (torso ↔ waist plate) |
| – | the small 2 mm screws that come with the servos |

## Wiring

| NodeMCU | PCA9685 |
|---|---|
| D2 (GPIO4) | SDA |
| D1 (GPIO5) | SCL |
| 3V3 | VCC |
| GND | GND (common ground with the servo supply) |

* Servo power (5–6 V, 5 A+) goes to the PCA9685 **V+** terminal. Never power servos from the NodeMCU.
* Power the NodeMCU separately from 5 V on VIN so servo current spikes cannot reset it.

PCA9685 channels:

| Joint | Left leg | Right leg |
|---|---|---|
| Hip | 0 | 8 |
| Thigh yaw | 1 | 9 |
| Knee A | 2 | 10 |
| Knee B | 3 | 11 |
| Ankle pitch | 4 | 12 |
| Ankle roll | 5 | 13 |
| Toe | 6 | 14 |

## Firmware

1. Arduino IDE → board **NodeMCU 1.0 (ESP-12E Module)**; install the library **Adafruit PWM Servo Driver Library**.
2. Open `firmware/leg_walker/leg_walker.ino`, set `ROBOT_MASS_G` to your real robot weight, upload.
3. Join the WiFi **BipedBot** (password `walker1234`) and open <http://192.168.4.1>,
   or use the Serial Monitor at 115200 baud.

Serial commands: `c` centre · `k` check signs · `s` stand · `w` walk · `f` fast walk · `h` short quick steps · `p` stop walking · `x` relax.

| Preset | Cycle | Step | Speed |
|---|---|---|---|
| NATURAL (default) | 1.20 s | 36 mm | ≈ 50 mm/s |
| QUICK | 1.15 s | 36 mm | ≈ 54 mm/s |
| SHORT (`h`) | 0.66 s | 27 mm | ≈ 72 mm/s |

### First run (hold the robot in the air!)

1. `c` – all servos to centre. Fit the horns so every joint is in its neutral position.
2. `k` – watch each joint move. If one moves the wrong way, flip its `sign` in the `CFG` table in the sketch.
3. `s` – stand pose. Adjust the `off` values in `CFG` until the legs are straight and the feet are flat.
4. Only then try `w`, still held in the air, then on the floor.

## Limitations (please read)

* **Weight limit ≈ 450 g for the whole robot.** At each weight shift the ankle-roll servo must hold roughly
  robot weight × 38 mm, and an MG90S (≈ 2 kg·cm) cannot do much more. Heavier robots will stall or overheat the roll servos.
  Many MG90S lift less: people who tested theirs at about 5 V got 0.5 to 1.7 kg·cm. At 1.2 kg·cm the limit is 315 g, and the parts
  in the bill of materials weigh about 400 g without a battery. Test one servo first, or use an MG92B (same size) for the two ankle rolls.
* **It cannot run or jump.** MG90S servos are too slow and too weak.
* **Not tested on hardware.** The gait and torque figures come from a simulation model written for this project.
  The firmware's gait maths were compared against that model on a PC; the WiFi / PCA9685 / web-server part of the
  sketch has **not been compiled or run**. Expect to debug.
* Servo directions and offsets must be checked on your own build (step 2–3 above).
* The firmware does **not** read the gyro, does **not** use the second NodeMCU and does **not** move the waist servo.
  The box only provides space and mounting for them.
* The printed parts, 3MF/STL files and assembly were checked for watertight meshes and for overlaps in software;
  physical fit depends on your printer and servos – print one leg first.
* This is only the lower body. There is no torso or arms.

## Regenerating the CAD

```bash
cd cad
pip install -r requirements.txt
python3 build.py out          # one leg
python3 build_full.py         # both legs + pelvis + waist plate  -> out/full/
python3 build_box.py          # electronics box                   -> out/box/
python3 tune.py               # gait speed / torque model
```
Run the scripts from inside the `cad/` folder; `build_full.py` imports `build.py`.

## License

No license has been chosen yet. Add a `LICENSE` file on GitHub (Add file → Create new file → type `LICENSE`)
before others reuse the design.
