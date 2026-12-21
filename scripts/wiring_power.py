"""Battery and power wiring only. Data and signal wiring is wiring_overview.py.

Two independent batteries: the 6S pack feeds the computer and sensors
through a 12 V DC-DC converter, and the Orin's 5 V header pin feeds the
PCA9685's logic; the 3S pack feeds the ESC, whose BEC powers the receiver
and the steering servo. Each has its own cell monitor with an alarm on the
balance lead.
"""

from __future__ import annotations

from wiring_schematic import Device, Wire, render

PWR = "#d32f2f"

DRIVE_DEVICES = [
    # Drive: its own battery, straight into the ESC
    Device("bat3s", "battery-3s", 40, 70, "3S LiPo, 11.1 V", "own cell monitor", bold=True),
    Device("ptsw", "powertrain-switch", 340, 70, "powertrain switch"),
    Device("esc", "esc", 640, 70, "motor ESC", "Dynamite Fuze brushless"),
    Device("rx", "receiver", 640, 340, "RC receiver", "from the ESC's built-in BEC"),
    Device("servo", "servo", 340, 340, "steering servo", "from the ESC's built-in BEC"),
]

DRIVE_WIRES = [
    Wire(("bat3s", "right", 0.5), ("ptsw", "left", 0.5), PWR, "11.1 V"),
    Wire(("ptsw", "right", 0.5), ("esc", "left", 0.5), PWR, "switched"),
    Wire(("esc", "bottom", 0.5), ("rx", "top", 0.5), PWR, "6 V BEC"),
    Wire(("rx", "left", 0.5), ("servo", "right", 0.5), PWR, "6 V BEC"),
]

COMPUTER_DEVICES = [
    Device("bat6s", "battery-6s", 40, 70, "6S LiPo, 22.2 V", "own cell monitor", bold=True),
    Device("upsw", "upper-power-switch", 340, 70, "upper power switch"),
    Device("dcdc", "dcdc-12v", 640, 70, "DC-DC", "22.2 V to 12 V"),
    Device("orin", "orin", 20, 400, "Jetson AGX Orin", "DC jack in; 5 V out", bold=True),
    Device("zedlink", "zed-link", 340, 400, "ZED Link", "powers the ZED over GMSL2"),
    Device("lidar", "lidar", 640, 400, "LiDAR"),
    Device("g5", "moxa-5g", 940, 400, "5G router", "optional; 12 V at 2 A"),
    Device("pca", "pca9685", 40, 720, "PCA9685", "logic only; V+ unused"),
]

COMPUTER_WIRES = [
    Wire(("bat6s", "right", 0.5), ("upsw", "left", 0.5), PWR, "22.2 V"),
    Wire(("upsw", "right", 0.5), ("dcdc", "left", 0.5), PWR, "switched"),
    # A 12 V bus under the first row, one drop per load; the optional 5G
    # router hangs off a dashed line of its own.
    Wire(("dcdc", "bottom", 0.5), ("orin", "top", 0.5), PWR, "12 V", via=[(None, 320)],
         label_on=1),
    Wire(("dcdc", "bottom", 0.5), ("zedlink", "top", 0.5), PWR, "", via=[(None, 320)]),
    Wire(("dcdc", "bottom", 0.5), ("lidar", "top", 0.5), PWR, ""),
    Wire(("dcdc", "bottom", 0.8), ("g5", "top", 0.5), PWR, "12 V, optional",
         via=[(None, 350)], dashed=True, label_on=1),
    # The Orin's 5 V header pin feeds the PCA9685's logic
    Wire(("orin", "bottom", 0.5), ("pca", "top", 0.5), PWR, "5 V, pin 4", label_dy=0),
]


def _title(text: str) -> str:
    return (f'<text x="40" y="44" font-family="DejaVu Sans, sans-serif" font-size="22" '
            f'font-weight="bold" fill="#212121">{text}</text>')


def render_drive() -> str:
    return render(880, 560, DRIVE_DEVICES, DRIVE_WIRES, _title("Drive: 3S battery"))


def render_computer() -> str:
    return render(1170, 930, COMPUTER_DEVICES, COMPUTER_WIRES,
                  _title("Computer and sensors: 6S battery"))
