# Core Components

The parts list of the vehicle. How the parts are combined is in
[Vehicle Build Variants](../../platform-models.md), how they are mounted in
[Vehicle Assembly](../../getting-started/hardware-assembly.md), and how they are connected in
[Wiring Diagrams](./wiring-diagrams.md).

## Base Vehicle

Every build uses these parts.

| Group | Part | Model |
|---|---|---|
| Chassis | RC truck kit, 16 × 11 × 5 inch | Tekno TKR9500 |
| Powertrain | brushless motor | 4274, 1500 kV |
| | electronic speed controller (ESC) | Dynamite Fuze brushless |
| | steering servo | model to be recorded |
| | PWM driver | PCA9685, 16 channels |
| | RC transmitter and receiver | model to be recorded |
| | selector switch, Orin or transmitter | model to be recorded |
| Computer | onboard computer | NVIDIA Jetson AGX Orin Developer Kit, 64 GB or 32 GB |
| | storage | Micron P3 Plus 1000 GB SSD |
| Camera | stereo camera with built-in IMU | ZED X Mini, 2.2 mm lens, with polarizer |
| | capture card | ZED Link |
| | camera cable | GMSL2 Fakra, female to female, 0.3 m |
| Speed sensor | Hall effect module | KY-003 |
| | wheel magnets | 12 small neodymium magnets |
| Power | upper battery, computer and sensors | Gens ACE 5000 mAh 45C 22.2 V 6S1P, XT60 |
| | lower battery, drive | 11.1 V 3S LiPo, model to be recorded |
| | DC-DC converter | 24 V in, 12 V 10 A out |
| | circuit breaker | 4230-T110-K0BE-8AB8 |
| | cell monitors, one per battery | model to be recorded |

*Table 1. Core parts of the vehicle.*

The vehicle's IMU is the one in the ZED X Mini. There is no separate IMU.

### Jetson Interfaces

| Interface | Ports |
|---|---|
| Ethernet | one RJ45, up to 10 GbE; the LiDAR uses it |
| USB | 4 × USB 3.2 Type-A, 2 × USB 3.2 Type-C |
| GPIO | [40-pin header](./wiring-diagrams.md#jetson-agx-orin-40-pin-header) with I2C, SPI, UART and PWM |
| PCIe | M.2 Key M and Key E slots |
| Display | DisplayPort |

## LiDAR Sensors

The LiDAR is optional, and the vehicle carries one at a time.

| Model | Type |
|---|---|
| Seyond Robin-W | solid-state, 120° horizontal field of view |
| Velodyne VLP-32C | spinning, 360° (end of life) |
| Velodyne VLP-16 | spinning, 360° |
| Blickfeld Cube1 | solid-state, 70° horizontal field of view (end of life) |

*Table 2. Supported LiDAR sensors.*

A spinning LiDAR sees all around, which suits point cloud localization (NDT). A solid-state
LiDAR sees only ahead, with a higher point density. For what each model supports, see the
[Sensor Capability Matrix](./sensor-capability-matrix.md).

## 5G/LTE Communication

The Ataya Harmony kit has been deployed on the vehicle at NEWSLab, National Taiwan
University.

| Part | Role |
|---|---|
| Ataya Harmony 5G Core Network Kit | the core network, in a 28-inch suitcase |
| Askey 5G Sub-6 Indoor Small Cell | the base station, connected to the core network |
| MOXA CCG-1500 series gateway | the 5G router on the vehicle |

*Table 3. 5G/LTE parts.*

Specifications and quotes are on [Ataya's website](https://www.ataya.io/). To find the bands
available in your region, search the
[Spectrum Monitoring database](https://www.spectrummonitoring.com/frequencies.php). The
installation is described in [5G/LTE Deployment](../networking/5g-deployment.md).

## Procurement

You can order the vehicle from Hennes Co., with optional extra parts. Request a quote on
their [Robot Kingdom](https://robotkingdom.com.tw/contact/) website. Batteries are not
included, because of shipping restrictions: buy them locally. For LiDARs and 5G parts,
consult your local agent.
