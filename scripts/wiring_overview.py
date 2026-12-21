"""The signal and data wiring, in two figures that each fit a phone screen:

- data: the sensors, the 5G router and the hall sensor into the Jetson;
- drive: the Jetson's PWM driver, the RC receiver and the selector switch
  out to the ESC, the motor and the steering servo.

Power wiring is wiring_power.py; the Orin header, pin by pin, is
wiring_orin_header.py.
"""

from __future__ import annotations

from wiring_schematic import Device, Wire, legend, render

ETH, USB, CAM, I2C, SIG, MOTOR = "#1f77b4", "#17becf", "#9467bd", "#2ca02c", "#ff7f0e", "#7f7f7f"

DATA_DEVICES = [
    Device("zed", "zed-x-mini", 40, 40, "ZED X Mini", "stereo camera + IMU"),
    Device("zedlink", "zed-link", 300, 40, "ZED Link", "capture card"),
    Device("lidar", "lidar", 300, 280, "LiDAR", "VLP-32C, Robin-W or Cube1"),
    Device("g5", "moxa-5g", 300, 520, "5G router", "optional; MOXA OnCell G4302"),
    Device("gps", "gps", 300, 760, "GNSS receiver", "optional"),
    Device("orin", "orin", 640, 360, "Jetson AGX Orin", "", bold=True),
    Device("hall", "ky003", 660, 40, "KY-003 hall sensor", "rear wheel, 12 magnets"),
]

DATA_WIRES = [
    Wire(("zed", "right", 0.4), ("zedlink", "left", 0.4), CAM, "GMSL2", arrow=False),
    # Lanes into the Orin's left side: the wire entering higher takes the
    # outer lane on the way down, the one entering lower on the way up, so
    # none cross.
    Wire(("zedlink", "right", 0.4), ("orin", "left", 0.2), CAM, "Samtec CSI", via=[(600, None)],
         arrow=False, label_on=1),
    Wire(("lidar", "right", 0.4), ("orin", "left", 0.4), ETH, "Ethernet", via=[(560, None)],
         arrow=False, label_on=2),
    Wire(("g5", "right", 0.4), ("orin", "left", 0.6), USB, "USB-Ethernet",
         via=[(560, None)], dashed=True, arrow=False, label_on=1),
    Wire(("gps", "right", 0.4), ("orin", "left", 0.8), USB, "USB", via=[(600, None)],
         dashed=True, arrow=False, label_on=1),
    Wire(("hall", "bottom", 0.5), ("orin", "top", 0.4), SIG, "GPIO 16"),
]

DATA_LEGEND = legend(40, 290, "Connections", [
    ("Ethernet", ETH, False), ("USB", USB, False), ("camera (CSI, GMSL2)", CAM, False),
    ("GPIO", SIG, False), ("dashed: optional", "#9e9e9e", True),
])

DRIVE_DEVICES = [
    Device("orin", "orin", 40, 300, "Jetson AGX Orin", "", bold=True),
    Device("pca", "pca9685", 340, 540, "PCA9685 PWM driver", "I2C bus 7, address 0x40"),
    Device("rx", "receiver", 640, 40, "RC receiver", "paired with the joystick"),
    Device("sel", "selector-switch", 640, 540, "selector switch", "Orin or joystick"),
    Device("motor", "motor", 960, 40, "brushless motor", "4274, 1500 kV"),
    Device("esc", "esc", 960, 300, "motor ESC", "Dynamite Fuze brushless"),
    Device("servo", "servo", 960, 780, "steering servo"),
]

DRIVE_WIRES = [
    Wire(("orin", "right", 0.75), ("pca", "left", 0.4), I2C, "I2C bus 7", via=[(300, None)],
         label_on=1),
    Wire(("pca", "right", 0.4), ("sel", "left", 0.4), SIG, "ch0, ch1"),
    Wire(("rx", "bottom", 0.5), ("sel", "top", 0.5), SIG, "throttle, steer"),
    Wire(("sel", "right", 0.3), ("esc", "left", 0.5), SIG, "throttle", via=[(890, None)],
         label_on=1),
    Wire(("sel", "right", 0.7), ("servo", "left", 0.4), SIG, "steer", via=[(910, None)],
         label_on=1),
    Wire(("esc", "top", 0.5), ("motor", "bottom", 0.5), MOTOR, "3 phases"),
]

DRIVE_LEGEND = legend(40, 40, "Connections", [
    ("I2C", I2C, False), ("PWM pulses", SIG, False), ("motor phases", MOTOR, False),
])


def render_data() -> str:
    return render(900, 980, DATA_DEVICES, DATA_WIRES, DATA_LEGEND)


def render_drive() -> str:
    return render(1180, 990, DRIVE_DEVICES, DRIVE_WIRES, DRIVE_LEGEND)
