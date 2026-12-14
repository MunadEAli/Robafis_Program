# ColonyAFIS onboard software

PlatformIO project for the ROBAFIS 2026 robot (MegaPi).

## ColonyAFIS console and bench firmware

The [Mac console](Deliverables/ColonyAFIS_Control/Robot-Console.md) pairs with the [bench project](Codes/Test/README.md). Open **Codes/Test** as the PlatformIO project for those sketches. The root PlatformIO project remains the team's original application. Keep both new directories in their current locations.

### First run on macOS

Install Xcode Command Line Tools, Miniconda under `~/miniconda3` and Webots at `/Applications/Webots R2025b.app`. From the repository root, run these commands once. Skip environment creation if ROBAFIS already exists with Python 3.12 and pyserial.

```sh
cd Deliverables/ColonyAFIS_Control
"$HOME/miniconda3/bin/conda" env create -f environment.yml
./Setup.command
open ColonyAFIS.app
```

Setup builds the local app and writes Webots interpreter paths for this checkout. Repeat setup after Swift changes. Double-click the app for subsequent runs. Start with **Line following → Simulation**. The simulator runs one leg. USB and Bluetooth use the actual board and require separate operator actions. Confirm the firmware, wiring and [commissioning checks](Deliverables/ColonyAFIS_Control/Commissioning.md) before physical tests. Delivery stays locked until measured calibration is complete. Keep local measurements and session logs out of commits.

### Offline checks

Run `pio test -e test` from Codes/Test. From Deliverables/ColonyAFIS_Control, run the following without connecting a board.

```sh
swiftc console/BenchLink.swift console/tests/main.swift -o /tmp/colony-link-tests
/tmp/colony-link-tests
"$HOME/miniconda3/envs/ROBAFIS/bin/python" -B verification/generate.py --check
"$HOME/miniconda3/envs/ROBAFIS/bin/python" -B verification/interlocks.py
```

## Team onboard project

- `include/robot_design.h` - the robot's mechanical dimensions from the CAD (size, wheels, arm, sensor positions). Owned by the mechanical designer; see [docs/mechanical_interface.md](docs/mechanical_interface.md).
- `include/config.h` - every other tunable number (limits, track layout, motors, timing). Change values here only.
- `src/main.cpp` - current firmware (step 1: smoke test).
- `src/core/` - pure logic with no Arduino code, testable on the PC.
- `test/` - unit tests that run on the PC: `pio test -e test` (uses MSYS2 gcc from `D:\Tools\msys64\ucrt64\bin`, which must be on PATH). `test_robot_design` checks the mechanical design against the competition limits; add `-v` to see its report.

Every push to GitHub runs the design check, the PC tests and the robot build automatically (Actions tab: green tick = all good).

Build: PlatformIO check-mark button. Upload: PlatformIO arrow button. Serial monitor: plug button (115200 baud).
