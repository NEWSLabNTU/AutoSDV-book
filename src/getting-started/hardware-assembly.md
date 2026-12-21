# Vehicle Assembly

How the vehicle is built up on its 16 × 11 × 5 inch chassis, and how to install and switch on
its batteries. Get the parts from
[Core Components](../reference/hardware/core-components.md), and connect them as in
[Wiring Diagrams](../reference/hardware/wiring-diagrams.md).

## Vehicle Layers

The vehicle has three layers, from top to bottom:

- <span style="color: Yellow">Yellow</span>: the onboard computer, the sensors and the
  additional mounts.
- <span style="color: Red">Red</span>: the power supply of the yellow layer.
- <span style="color: DodgerBlue">Blue</span>: the powertrain with its own battery, because it
  needs a different voltage.

<figure style="width: 80%; text-align: center;">
	<img src="../../figures/vehicle_parts.jpg" alt="Vehicle parts.">
	<figcaption>Figure 1. Vehicle layers from top to bottom: onboard computer, power supply and powertrain.</figcaption>
</figure>

## Steering Servo

1. Secure the servo to the chassis.
2. Centre the servo before you connect the linkage: send it the car's `init_steer` count
   (see [Steering Servo](../guides/vehicle-control/hardware.md#steering-servo)).
3. Connect the servo horn to the steering linkage with the front wheels straight.
4. Check that the wheels reach both ends without binding.

Then [calibrate the steering](../tutorial/09-drive-the-vehicle.md#step-3-steering-calibration).

## Hall Sensor and Magnets

1. Clean the rim of the rear wheel.
2. Glue the 12 magnets around it, evenly spaced (one every 30°), all with the same pole
   facing the sensor.
3. Fix the KY-003 module to the chassis, less than 5 mm from the path of the magnets. It must
   not touch the wheel.
4. With the sensor powered, turn the wheel by hand. The module's LED must blink once per
   magnet. If it does not, adjust the position or the gap.

Then [check the wheel speed](../tutorial/09-drive-the-vehicle.md#step-1-wheel-speed-sensor-check)
with the car on the floor.

## Batteries

The *upper* battery (1 in Figure 2) powers the computer and the sensors. The *lower* battery
(2) powers the motor and the steering. Voltages and loads are in
[Power](../reference/hardware/wiring-diagrams.md#power).

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../figures/lipo_batteries.webp" alt="Lithium polymer battery examples.">
	<figcaption>Figure 2. Battery examples. The lower battery in the photo is a 2S pack; the vehicle now uses 3S.</figcaption>
</figure>

Each battery has a yellow XT60 power plug and a white JST-XH balance plug (Figure 3). Plug the
JST-XH into a voltage monitor (Figure 4). It beeps when the voltage is low.

<figure style="width: 50%; text-align: center; margin: auto;">
	<img src="../../figures/battery_connectors.webp" alt="Battery connectors.">
	<figcaption>Figure 3. XT60 and JST-XH connectors.</figcaption>
</figure>

<figure style="width: 40%; text-align: center; margin: auto;">
	<img src="../../figures/voltage_monitor.webp" alt="Battery voltage monitor.">
	<figcaption>Figure 4. Battery voltage monitor.</figcaption>
</figure>

### Upper Power

!!! warning "Switch the power off before you install or remove the battery"

    This protects the computer and the sensors from voltage spikes.

1. Put the battery in its dock (1 in Figure 5).
2. Connect the battery to the cable (2).
3. Turn on the power switch (3, and Figure 6).

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../figures/battery_installation_steps.jpg" alt="Upper power start up procedure.">
	<figcaption>Figure 5. Upper power: dock (1), cable (2) and switch (3).</figcaption>
</figure>

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../figures/upper_power_switch_with_arrow.jpg" alt="Turn on power switch">
	<figcaption>Figure 6. Upper power switch.</figcaption>
</figure>

### Lower Power

1. Put the battery in its dock in the bottom layer (1 in Figure 7).
2. Turn on the switch (2).

<figure style="width: 60%; text-align: center; margin: auto;">
	<img src="../../figures/lower_power_installation.webp" alt="Lower power start up procedure">
	<figcaption>Figure 7. Lower power: dock (1) and switch (2).</figcaption>
</figure>

## Docks

The vehicle has three docks for sensors and communication equipment: the front dock (1), the
top dock (2) and the rear dock (3). The figure shows two builds.

<table align="center" border="0">
  <tbody>
    <tr>
      <td align="center" valign="bottom">
        <img src="../../figures/sensor_mounts-1.webp" alt="Sensor mounts example 1" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../figures/sensor_mounts-2.webp" alt="Sensor mounts example 2" width="80%"/>
      </td>
    </tr>
  </tbody>
</table>

What each build carries:

<table align="center" border="0">
  <thead>
    <tr>
      <th align="center">No.</th>
      <th align="center">Front Dock</th>
      <th align="center">Top Dock</th>
      <th align="center">Rear Dock</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td align="center" valign="middle" rowspan="2">1</td>
      <td align="center" valign="bottom">
        <img src="../../figures/front_dock-1.webp" alt="Front dock example 1" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../figures/top_dock-1.webp" alt="Top dock example 1" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../figures/rear_dock-1.webp" alt="Rear dock example 1" width="80%"/>
      </td>
    </tr>
    <tr>
      <td align="center">Seyond Robin-W LiDAR</td>
      <td align="center">MOXA 5G Module</td>
      <td align="center">LiDAR Ethernet Adaptor</td>
    </tr>
    <tr>
      <td align="center" valign="middle" rowspan="2">2</td>
      <td align="center" valign="bottom">
        <img src="../../figures/front_dock-2.webp" alt="Front dock example 2" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../figures/top_dock-2.webp" alt="Top dock example 2" width="80%"/>
      </td>
      <td align="center" valign="bottom">
        <img src="../../figures/rear_dock-2.webp" alt="Rear dock example 2" width="80%"/>
      </td>
    </tr>
    <tr>
      <td align="center">Velodyne LiDAR Adaptor</td>
      <td align="center">Velodyne 32C LiDAR</td>
      <td align="center">Navigation Sensor Kit</td>
    </tr>
  </tbody>
</table>

The usual combinations are in [Vehicle Build Variants](../platform-models.md).
