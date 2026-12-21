# Wiring Diagrams

Every electrical connection on the vehicle: signals, power, and the Jetson's 40-pin header.
The parts are listed in [Core Components](./core-components.md). The figures are generated
from source in the book repository (`just diagrams`).

!!! warning "Disconnect both batteries before you change any wiring"

## Signals and Data

![Signal and data: sensors into the Jetson](../../figures/wiring/overview-data.svg)

![Signal and data: the Jetson out to the motor and the steering](../../figures/wiring/overview-drive.svg)

| Link | From | To | Carries |
|---|---|---|---|
| GMSL2 | ZED X Mini | ZED Link capture card | stereo video, the camera's IMU data, and the camera's power |
| Samtec CSI | ZED Link | Jetson AGX Orin (underside) | camera data |
| Ethernet | LiDAR | Jetson | point clouds |
| USB | 5G router (optional) | Jetson, through a USB-to-Ethernet adapter | uplink |
| USB | GNSS receiver (optional) | Jetson | position fixes, and the receiver's power; its PPS output is not wired |
| GPIO | KY-003 Hall sensor | Jetson header pin 16 | one low pulse per magnet |
| I2C bus 7 | Jetson header pins 3 and 5 | PCA9685 | PWM commands |
| PWM | PCA9685 channels 0 and 1 | selector switch | the Orin's throttle and steering pulses |
| PWM | RC receiver | selector switch | the transmitter's throttle and steering pulses |
| PWM | selector switch | motor ESC, steering servo | the source that the switch selects |
| 3 phases | motor ESC | brushless motor | motor current |

The selector switch decides who drives: the Orin through the PCA9685, or the transmitter
through the receiver. The Orin is not told which.

## Power

![Power: the drive battery](../../figures/wiring/power-drive.svg)

![Power: the computer and sensor battery](../../figures/wiring/power-computer.svg)

Two batteries feed two separate sides. Only the signal ground connects them, and neither
battery charges or feeds the other.

| Rail | Source | Loads |
|---|---|---|
| 22.2 V | upper battery (6S LiPo), through the upper power switch | DC-DC converter |
| 12 V | DC-DC converter | Jetson AGX Orin (DC jack), ZED Link, LiDAR, 5G router |
| 11.1 V | lower battery (3S LiPo), through the powertrain switch | motor ESC |
| 6 V | the ESC's built-in BEC, over its receiver lead | RC receiver, steering servo |
| 5 V | Jetson header pins 2 and 4 | KY-003, PCA9685 logic |

Each battery has an XT60 power plug and a JST-XH balance plug. A cell monitor on the balance
plug sounds an alarm when the voltage is low.

## Jetson AGX Orin 40-Pin Header

![40-pin header](../../figures/wiring/orin-header.svg)

Pin numbers are BOARD numbers, the ones `velocity_report.yaml` and Jetson.GPIO use. Pin 1
is at the top right when you face the header, marked by a white triangle on the carrier
board. Odd pins run along the top row. Pin names are NVIDIA's, from the carrier board
specification.

| Device | Label | Pin | Pin | Label | Device |
|---|---|---|---|---|---|
| | 3.3V | 1 | 2 | 5.0V | KY-003 |
| PCA9685 | I2C5_DAT (I2C bus 7) | 3 | 4 | 5.0V | PCA9685 |
| PCA9685 | I2C5_CLK (I2C bus 7) | 5 | 6 | GND | PCA9685 |
| | MCLK05 | 7 | 8 | UART1_TX | |
| | GND | 9 | 10 | UART1_RX | |
| | UART1_RTS | 11 | 12 | I2S2_CLK | |
| | GPIO32 | 13 | 14 | GND | KY-003 |
| | GPIO27 (PWM) | 15 | 16 | GPIO08 | KY-003 |
| | 3.3V | 17 | 18 | GPIO35 (PWM) | |
| | SPI1_MOSI | 19 | 20 | GND | |
| | SPI1_MISO | 21 | 22 | GPIO17 | |
| | SPI1_SCK | 23 | 24 | SPI1_CS0_N | |
| | GND | 25 | 26 | SPI1_CS1_N | |
| | I2C2_DAT (I2C bus 1) | 27 | 28 | I2C2_CLK (I2C bus 1) | |
| | CAN0_DIN | 29 | 30 | GND | |
| | CAN0_DOUT | 31 | 32 | GPIO09 | |
| | CAN1_DOUT | 33 | 34 | GND | |
| | I2S_FS | 35 | 36 | UART1_CTS | |
| | CAN1_DIN | 37 | 38 | I2S_SDIN | |
| | GND | 39 | 40 | I2S_SDOUT | |

The full pinout is on NVIDIA's
[hardware layout page](https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/hardware_layout.html).

## Sensor Connections

### LiDAR

One LiDAR at a time, on the Jetson's Ethernet port, powered from the 12 V rail. Addresses
are in the [Sensor Capability Matrix](./sensor-capability-matrix.md#lidar-hardware). The
UDP ports the shipped configuration expects:

| Model | UDP port | Time sync |
|---|---|---|
| Velodyne VLP-32C, VLP-16 | 2368 (data), 2369 (GNSS) | optional PPS input |
| Seyond Robin-W | 8010 | PTP (IEEE 1588) |

### Hall Sensor

| KY-003 | Jetson header |
|---|---|
| + | pin 2 (5 V) |
| - | pin 14 (GND) |
| S | pin 16 (GPIO08) |

At 5 V, the module's pull-up puts 5 V on the signal pin, which is a 3.3 V input. Add a
10 kΩ / 20 kΩ divider, or move the pull-up to 3.3 V.

## Motor and Steering Connections

### PCA9685 PWM Driver

| PCA9685 | Connects to |
|---|---|
| VCC | Jetson pin 4 (5 V) |
| GND | Jetson pin 6 |
| SDA | Jetson pin 3 (I2C5_DAT, bus 7) |
| SCL | Jetson pin 5 (I2C5_CLK, bus 7) |
| V+ | unused: the board only carries signals |
| channel 0 | motor ESC, through the selector switch |
| channel 1 | steering servo, through the selector switch |
| channels 2 to 15 | free |

The electrical characteristics of the board, the ESC and the servo are in
[Hardware Details](../../guides/vehicle-control/hardware.md).

### ESC and Servo

| Lead | Connects to |
|---|---|
| ESC battery input | lower battery, through the powertrain switch |
| ESC signal | selector switch (throttle) |
| ESC receiver lead, 6 V | RC receiver and steering servo supply |
| ESC phases (3) | brushless motor |
| Servo signal (white) | selector switch (steering) |
| Servo power (red) | 6 V from the ESC's BEC |
| Servo ground (black) | common ground |

## 5G Router Connections

The optional 5G router takes 12 V, at up to 2 A, from the DC-DC converter. Its Ethernet port
reaches the Jetson through a USB-to-Ethernet adapter. See
[5G/LTE Deployment](../networking/5g-deployment.md).

## Wiring Practice

- Connect the drive battery last, and disconnect it first.
- Check the polarity before you switch on.
- Use wire rated for the current on both battery leads and the motor phases. The drive side
  carries roughly 10 A to 30 A, and the servo up to 1.5 A.
- Fit a fuse on the battery lead, rated about 10% above the largest expected current.
- Route the hall sensor's cable and other signal wires away from the motor and ESC leads.
  Use shielded cable for a signal run longer than 30 cm.
- Use proper connectors, and insulate every joint with heat shrink.

## Related

- [Vehicle Assembly](../../getting-started/hardware-assembly.md): the mechanical build
- [Core Components](./core-components.md): the parts list
