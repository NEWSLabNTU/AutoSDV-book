# 5G/LTE Deployment

How to give the vehicle a private 5G connection outdoors, with the Ataya Harmony system as
the example. The parts are listed in
[Core Components](../hardware/core-components.md#5glte-communication), and the router's
wiring is in [Wiring Diagrams](../hardware/wiring-diagrams.md#5g-router-connections).

## Outdoor Setup Example

<figure style="width: 80%; text-align: center; margin: auto;">
	<img src="../../../figures/5G_setup_example.webp" alt="5G core network and antenna setup example">
	<figcaption>Figure 1. The core network box (1) and the small cell base station (2).</figcaption>
</figure>

<figure style="width: 40%; text-align: center; margin: auto;">
	<img src="../../../figures/vehicle_top_mount.jpg" alt="5G cellular gateway installation">
	<figcaption>Figure 2. The 5G gateway on top of the vehicle.</figcaption>
</figure>

The signal reaches up to 600 meters. Within that area, latency and bandwidth stay more stable
than with Wi-Fi.

- **Mount the gateway outside the vehicle body.** Reception inside is poor.
- **Keep the driving area inside the antenna's coverage.** Base station antennas are usually
  directional.
- **Check for buildings near the base station.** They affect the range.

## Network Architecture

<figure style="width: 100%; text-align: center; margin: auto;">
	<img src="../../../figures/5G_network_architecture.png" alt="5G network architecture">
	<figcaption>Figure 3. Ataya 5G network architecture (example).</figcaption>
</figure>
