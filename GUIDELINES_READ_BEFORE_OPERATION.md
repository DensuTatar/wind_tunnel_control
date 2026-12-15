# Wind Tunnel Control – Core XZ Traverser

The speed measurement system in the PROTOFLOW windtunnel can be operated using one single USB cable connected to the ESP32. Even then every command can be put through the UI and the results can be visualized through UI as well. This is a user friendly instruction manual for how to operate the code, which commands to use, which libraries to download on VS code and which files are important and which ones are not so that the user does not get lost through the files. That is if one has the patience to read this.

## 1. Installation and launch

**Required:** Python 3.11 (recommended). VS Code and Conda are optional; no new environment is required. Libraries: `PySide6` (UI), `pyserial` (USB), `pyqtgraph` (plots), `numpy` (calculations).

**First-time setup** (terminal in repository root):

```powershell
cd UI/wind_tunnel_ui
python -m pip install -r requirements.txt
```

**Launch the UI** (from repository root):

```powershell
cd UI/wind_tunnel_ui
python main.py
```

If already in `UI/wind_tunnel_ui`, skip `cd`. On Windows, use `py` if `python` is not recognised. Install Python first if neither works. An existing virtual or Conda environment can also be used.

**UI:** Select Simulation, Custom ESP32 movement only, or Custom ESP32 + sensors. First one, as the name suggests, is for movement only. Second one is for both measurement and movement. For hardware: select COM port → Connect → verify hardware and arm → HOME. For sensor scans: START BASELINE → START AUTOMATIC SCAN → START REFINEMENT (ROUND 1).

## 2. Arduino IDE and serial commands

Install **ESP32 by Espressif Systems**; select ESP32 Dev Module (or matching board) and COM port. Open and upload `arduino/base_esp32/base_esp32.ino`. Serial Monitor: **115200 baud, Newline**.

| Command | Purpose |
|---|---|
| `PING` / `CAPS` | Check connection / motion limits and status |
| `LIMITS` | Check X/Z end switches (0 = released, 1 = pressed) |
| `MODE` / `POS` | Real/demo sensor mode / current position |
| `HOME` | Reference Z then X to (0,0) |
| `MOVE,20,30,60` | Move to X=20, Z=30 mm at 60 mm/min (although this is very slow, recommended it 4500 mm/min for quick slow movement) |
| `MEASURE` | Read FS7 output voltage (V); pressure/temperature not implemented |
| `RECOVERY`| Used during homing bypass to manually enter the coordinates the carriage needs to move to. RECOVERY,NA,NA,UNHOMED will be seen
| `!` | Software stop request (not an emergency stop) |

Close Serial Monitor before connecting the UI. Use the UI for normal motion. For initial bench tests, set `MOTION_ENABLED=false`; verify wiring, switches, clearance, vertical restraint and independent physical stop before enabling motion.

## 3. Main file tree and editable files
Main file to operate for movement is config. where pins, speed, acceleration are all defined. Whenever a change
is done, the user must save it and close the UI if necessary before launching it again just to be sure.

```text
wind_tunnel_control/
├── arduino/base_esp32/
│   ├── base_esp32.ino       # Serial commands / firmware entry
│   ├── config.h             # Pins, travel, speed, acceleration, ADC, flags
│   ├── motor_control.cpp/.h # Core XZ kinematics, homing, movement
│   └── sensors.cpp/.h       # Sensor acquisition / additional sensors
├── UI/wind_tunnel_ui/
│   ├── main.py              # Launch UI
│   ├── gui.py               # Layout, buttons, plots
│   ├── requirements.txt     # Python dependencies
│   ├── machine_settings.py  # Travel and feed limits (match config.h)
│   ├── measurement_settings.py # Grid, sampling, FS7 calibration, refinement
│   └── backend/
│       ├── controller.py    # Motion and scan workflow
│       ├── custom_esp32_adapter.py # USB communication
│       └── measurement/     # baseline, grid, sampling, fs7, refinement (.py)
├── tests/                   # Firmware tests (UI has its own tests/)
└── README.md
```

Previous FluidNC and legacy folders, if retained, are not needed for normal operation.

**Results:** `UI/wind_tunnel_ui/measurements/<source>/` (real/demo/simulation) stores baseline, scan and refinement files. FS7 voltage is converted to m/s on the PC. Demo/simulation data are not experimental data.
