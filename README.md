# SHG Angle Scan GUI

Desktop control software for automated second-harmonic-generation (SHG) half-wave-plate angle scans. The GUI coordinates a **Holmarc motorized rotation stage** over serial communication with a Stanford Research Systems SR830 lock-in amplifier through NI-VISA, streams every measurement point to CSV, and displays live multi-trace plots.

## What it does

- Controls a Holmarc motorized rotation stage directly over a serial connection, including ping, home, angular motion, and stop handling.
- Configures and reads an SR830 lock-in amplifier through PyVISA using `SNAP? 1,2,3,4`.
- Acquires one or more scans over a complete 360° rotation, with a user-selected angular step.
- Supports configurable lock-in settling and repeated-read averaging.
- Shows live overlays for either **X/Y** or **R/Theta** channels.
- Saves a crash-resilient CSV continuously during acquisition and writes a PNG of the final plots.

## Hardware and software prerequisites

- A Windows control PC with Python 3.10 or newer.
- A Holmarc motorized rotation stage and its compatible serial controller, connected to a COM port.
- A Stanford Research Systems SR830 connected through a working NI-VISA-supported interface.
- NI-VISA installed and able to enumerate the SR830 resource.
- Python packages listed in `requirements.txt`.

`tkinter` is included with standard Windows Python installers. On a minimal Linux installation, install the distribution package that provides Tk support before launching the GUI.

## Installation

Clone the repository and create an isolated Python environment:

```powershell
git clone https://github.com/YOUR-USERNAME/shg-angle-scan-gui.git
cd shg-angle-scan-gui
py -m venv .venv
.venv\Scripts\Activate.ps1
py -m pip install --upgrade pip
py -m pip install -r requirements.txt
```

For Command Prompt, activate the environment with:

```bat
.venv\Scripts\activate.bat
```

## Run

```powershell
py SHGAngleScanGUI_v1.py
```

## Typical workflow

1. Connect the Holmarc rotation stage using the correct COM port and confirm communication with **Ping**.
2. Refresh VISA resources, select the SR830 resource, and connect.
3. Set the SR830 sensitivity, time constant, filter slope, reserve, and SYNC setting.
4. Set the sample name, output directory, angle step, number of traces, and acquisition timing.
5. Home the rotation stage, then start the scan.
6. The GUI writes `<sample>_angle_snap.csv` during acquisition and `<sample>_plots.png` when the scan finishes.

The CSV contains the timestamp, trace number, total point index, wrapped and unwrapped angles, and the SR830 X, Y, R, and Theta readings.

## Operational notes

- The Holmarc stage calibration, motion direction, speed conversion, and home-search safety cap are defined in the program. Verify them against the connected hardware before a full unattended scan.
- The GUI requires the angular step to divide 360° exactly and to be an integer multiple of the configured stage resolution.
- Acquisition files are ignored by Git by default so measurement data is not accidentally committed with control software.

## Repository layout

```text
.
├── SHGAngleScanGUI_v1.py  # application
├── requirements.txt                                       # Python dependencies
├── README.md                                              # setup and use
└── .gitignore                                             # local/generated files
```
