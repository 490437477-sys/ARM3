# ARM4 — five-axis desktop robotic arm

Documentation, firmware and host software for the ARM4 kit: five MG995 servos on an Arduino UNO R3, two on-board joysticks, and three ways of driving it — the joysticks, a browser console, a Python desktop console.

A buyer needs nothing outside their language folder. Start with the quick-start guide in it.

## Languages

| Folder | Language | Inside |
|---|---|---|
| [`English/`](English) | English | buyer kit: quick start, manual, both consoles, firmware, code walkthroughs |
| [`Русский/`](Русский) | Русский | тот же комплект на русском языке |
| [`Español/`](Español) | Español | consola web, consola Python, firmware, manual en PDF |
| [`Português/`](Português) | Português (BR) | console web, console Python, firmware, manual em PDF |

Each buyer kit is numbered in reading order: 00 index, 01 quick start, 02 manual, 03 web and Python consoles, 04 firmware, 05 code walkthroughs, 06 legacy documents.

## Quick start

1. Power the arm from a 9 V / 2 A supply. USB carries communication only: a computer port cannot drive five MG995 servos, and trying will make the board reboot in a loop.
2. Work it from the joysticks first. Nothing to install, and it proves the hardware is sound.
3. Then open `03_Web_Console/arm_web_controller_en.html` in Chrome or Edge — the browser console needs no installation either. Python is only required for the desktop console, which adds dragging and trajectory recording.

On power-up all five servos go to 90°. That is the self-check pose written into the firmware, not a fault.

## Wiring

| Signal | Pin | Note |
|---|---|---|
| S0 base | D11 | 0–180° |
| S1 shoulder | D10 | 0–180° |
| S2 elbow | D9 | 0–180°, inverted inside the firmware |
| S3 wrist | D5 | 0–180° |
| S4 gripper | D7 | 0–90° only |
| Joystick 1 X / Y / button | A0 / A1 / D2 | button advances the gripper +3° per press |
| Joystick 2 X / Y / button | A3 / A2 / D4 | button retracts the gripper −3° per press |

> The servo pin order printed in the early control manual (D5, D9, D10, D11) belongs to a previous revision. Use the table above, or chapter 4 of the manual, or `servoPins[]` in the firmware. Getting it wrong swaps the base and the elbow, and every motion afterwards is scrambled.

## Serial protocol

9600 8N1, line ending **Newline**. Only digits, spaces, `h` and `s` are accepted; every other character is dropped silently.

| Command | Effect |
|---|---|
| `h` | print the help block |
| `s` | report the five current angles |
| `90` | all five axes to 90° |
| `0 60` | axis 0 to 60° |
| `0 90 90 90 40` | all five axes in one line |

Replies echo the target, never the actual angle — only `s` reports where the arm really is. At 25°/s a 90° move takes 3.6 s, so a command is accepted long before it is finished.

## Firmware and host applications

| File | What it is |
|---|---|
| `04_Firmware/servo_control_en/servo_control_en.ino` | the sketch: about 240 lines, stock Servo library, no other dependency |
| `03_Python_Console/arm_serial_console_en.py` | tkinter console, pyserial, merges commands per axis and throttles to 45 ms |
| `03_Web_Console/arm_web_controller_en.html` | single-file browser console over Web Serial, Chrome or Edge only |
| `mac/servo_control_mac.py` | an earlier English console build for macOS, kept as published |

Only one program may hold the serial port at a time: web console, Python console, Arduino Serial Monitor — one, never two.

## Safety

- 9 V / 2 A external supply. Never drive the servos from USB alone.
- Never move the arm by hand while it is powered; the gear train is plastic.
- Do not let the gripper stall against an object: stall current spikes and can reboot the board or burn a servo.
- Power off before plugging or unplugging any servo lead.

## Documentation

- Quick start — the 30-minute path from box to motion.
- User manual — specifications, wiring, protocol, trajectories, troubleshooting.
- Code walkthroughs — how the firmware and the Python console are put together, and where their limits are.

## Support

`qrcode.png` in the repository root is the print-ready QR code for this page: it resolves directly to <https://github.com/490437477-sys/ARM3> and can go on the box, the manual or a sticker.

Open an issue in this repository: <https://github.com/490437477-sys/ARM3/issues>