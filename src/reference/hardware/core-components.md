# Core Components

The vehicle's parts list. Combinations: [Vehicle Build Variants](../../platform-models.md);
mounting: [Vehicle Assembly](../../getting-started/hardware-assembly.md); connections:
[Wiring Diagrams](./wiring-diagrams.md).

## Base Vehicle

Every build uses these parts.

| Group | Part | Model |
|---|---|---|
| Chassis | RC truck kit, 16 × 11 × 5 inch | Tekno TKR9500 |
| Powertrain | brushless motor | 4274, 1500 kV |
| | electronic speed controller (ESC) | Dynamite Fuze brushless |
| | steering servo | |
| | PWM driver | PCA9685, 16 channels |
| | RC transmitter and receiver | |
| | selector switch, Orin or transmitter | |
| Computer | onboard computer | NVIDIA Jetson AGX Orin Developer Kit, 64 GB or 32 GB |
| | storage | Micron P3 Plus 1000 GB SSD |
| Camera | stereo camera with built-in IMU | ZED X Mini, 2.2 mm lens, with polarizer |
| | capture card | ZED Link |
| | camera cable | GMSL2 Fakra, female to female, 0.3 m |
| Speed sensor | Hall effect module | KY-003 |
| | wheel magnets | 12 small neodymium magnets |
| Power | upper battery, computer and sensors | Gens ACE 5000 mAh 45C 22.2 V 6S1P, XT60 |
| | lower battery, drive | 11.1 V 3S LiPo |
| | DC-DC converter | 24 V in, 12 V 10 A out |
| | circuit breaker | 4230-T110-K0BE-8AB8 |
| | cell monitors, one per battery | |

*Table 1. Core parts of the vehicle.*

The vehicle's only IMU is the ZED X Mini's.

## LiDAR Sensors

The LiDAR is optional, one at a time.

| Model | Type |
|---|---|
| Seyond Robin-W | solid-state, 120° horizontal field of view |
| Velodyne VLP-32C | spinning, 360° (end of life) |
| Velodyne VLP-16 | spinning, 360° |
| Blickfeld Cube1 | solid-state, 70° horizontal field of view (end of life) |

*Table 2. Supported LiDAR sensors.*

Per-model support: the
[Sensor Capability Matrix](./sensor-capability-matrix.md).

## 5G/LTE Communication

The Ataya Harmony kit is deployed on the vehicle at NEWSLab, National Taiwan University.

| Part | Role |
|---|---|
| Ataya Harmony 5G Core Network Kit | the core network, in a 28-inch suitcase |
| Askey 5G Sub-6 Indoor Small Cell | the base station, connected to the core network |
| MOXA CCG-1500 series gateway | the 5G router on the vehicle |

*Table 3. 5G/LTE parts.*

Specifications and quotes: [Ataya's website](https://www.ataya.io/). Bands in your region:
the [Spectrum Monitoring database](https://www.spectrummonitoring.com/frequencies.php).
Installation: [5G/LTE Deployment](../networking/5g-deployment.md).

## Procurement

Order the vehicle, with optional extra parts, from Hennes Co. via their
[Robot Kingdom](https://robotkingdom.com.tw/contact/) website. Shipping restrictions exclude
batteries: buy them locally. For LiDARs and 5G parts, consult your local agent.
