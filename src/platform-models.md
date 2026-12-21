# Vehicle Build Variants

Four builds share the same chassis, computer, camera and powertrain. They differ in the
LiDAR and the 5G router.

| | Base | 360° LiDAR | Solid-State | Connected |
|---|---|---|---|---|
| **LiDAR** | none | Velodyne VLP-32C or VLP-16 | Seyond Robin-W | Seyond Robin-W |
| **5G router** | no | no | no | yes |
| **Top dock** | free | LiDAR | free | 5G router |
| **Front dock** | free | free | LiDAR | LiDAR |
| **`sensor_suite`** | none shipped | `vlp32c_zed`, `vlp16_zed` | `robin_zed` | `robin_zed` |
| **NDT localization** | no | yes | yes, with a narrower view | yes, with a narrower view |
| **Battery life** | 40 min | 40 min | 40 min | 40 min |

<table align="center" border="0" style="margin: 2em 0;">
  <tr>
    <td align="center" valign="bottom">
      <a href="../figures/model_robin-w.webp" target="_blank">
        <img src="../figures/model_robin-w.webp" alt="Robin-W Solid-State LiDAR Kit" width="80%"/>
      </a>
    </td>
    <td align="center" valign="bottom">
      <a href="../figures/model_velodyne_32c.webp" target="_blank">
        <img src="../figures/model_velodyne_32c.webp" alt="Velodyne 32C LiDAR Kit" width="80%"/>
      </a>
    </td>
    <td align="center" valign="bottom">
      <a href="../figures/model_cube1_moxa-5g.webp" target="_blank">
        <img src="../figures/model_cube1_moxa-5g.webp" alt="Blickfeld Cube1 + MOXA 5G Kit" width="80%"/>
      </a>
    </td>
  </tr>
  <tr>
    <td align="center">
      <b>Robin-W Solid-State LiDAR Kit</b>
    </td>
    <td align="center">
      <b>Velodyne 32C LiDAR Kit</b>
    </td>
    <td align="center">
      <b>Cube1 LiDAR + MOXA 5G Kit</b>
    </td>
  </tr>
</table>

The parts are listed in [Core Components](reference/hardware/core-components.md). Fields of
view, ranges and driver support are in the
[Sensor Capability Matrix](reference/hardware/sensor-capability-matrix.md).

## Base Model

<figure style="width: 50%; text-align: center; margin: auto;">
	<img src="../figures/vehicle_side_1.png" alt="Base Model">
	<figcaption>The base vehicle, without a LiDAR</figcaption>
</figure>

The vehicle with its computer, camera and powertrain, ready for your own sensors. The shipped
[localization methods](guides/localization-methods.md) all need a LiDAR, so this build does
not localize until you add one. To connect a sensor of your own, see
[Adding a Sensor](guides/sensor-integration/adding-sensor.md).

## 360° LiDAR Model

A spinning Velodyne on the top dock. It sees all around the car, which suits mapping and NDT
localization.

<div class="grid" markdown style="grid-template-columns: repeat(3, 1fr);">

![car A, side](figures/vehicles/car-a/side.webp)

![car A, front-three-quarter](figures/vehicles/car-a/front-three-quarter.webp)

![car A, rear-three-quarter](figures/vehicles/car-a/rear-three-quarter.webp)

![car A, front](figures/vehicles/car-a/front.webp)

![car A, rear](figures/vehicles/car-a/rear.webp)

![car A, top](figures/vehicles/car-a/top.webp)

</div>

*A car with a Velodyne VLP-16 on the top bracket, the ZED X Mini at the front, and the Jetson
AGX Orin under the LiDAR (instance `car_a`). Click a photo to enlarge it.*

## Solid-State Model

A Seyond Robin-W on the front dock (instances `car_b` and `car_c`). It has no moving parts
and a high point density, but it sees only 120° ahead. NDT localization works, and indoors it
needs denser input than the default; see
[Route Planning and Autonomous Driving](tutorial/13-ndt-lap.md).

## Connected Model

The solid-state build with a 5G router on the top dock, for a remote connection to the car.
The router takes the place of a top-mounted LiDAR.

- The build weighs 11.3 kg, 33% more than without the 5G kit.
- It needs a 5G/LTE data plan or a private 5G network. See
  [5G/LTE Deployment](reference/networking/5g-deployment.md).
- The photo at the top shows it with a Blickfeld Cube1, which is end of life.

## Related

- [Vehicle Assembly](getting-started/hardware-assembly.md): build instructions
- [Software Installation](getting-started/installation/overview.md): software setup
