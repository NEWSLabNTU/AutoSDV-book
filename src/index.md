<figure style="text-align: center">
	<img src="figures/logo/logo_brand_gray.png" alt="The AutoSDV Project logo">
</figure>

# AutoSDV Documentation

AutoSDV, the *Autoware Software-Defined Vehicle*, is an affordable autonomous
driving platform for education and research: a small vehicle you can build
yourself and drive on real outdoor roads, running Autoware, the leading
open-source autonomous driving software. The project covers the whole stack,
from hardware specifications to software.

<figure style="text-align: center; margin: 1.5em auto; max-width: 640px;">
  <video autoplay loop muted playsinline style="width: 100%; border-radius: 8px;">
    <source src="figures/coss_outdoor_run_video/coss_outdoor_run.webm" type="video/webm">
  </video>
  <figcaption>Autonomous Navigation</figcaption>
</figure>

<table align="center" border="0">
  <tr>
    <td align="center" valign="middle" width="50%">
      <a href="figures/coss_park_outdoor_daytime.png" target="_blank">
        <img src="figures/coss_park_outdoor_daytime.png" alt="AutoSDV autonomous operation during daytime" style="width: 100%; border-radius: 4px;"/>
      </a>
    </td>
    <td align="center" valign="middle" width="50%">
      <a href="figures/coss_park_outdoor_night.png" target="_blank">
        <img src="figures/coss_park_outdoor_night.png" alt="AutoSDV autonomous operation at night" style="width: 100%; border-radius: 4px;"/>
      </a>
    </td>
  </tr>
  <tr>
    <td align="center">Daytime Operation</td>
    <td align="center">Night Operation</td>
  </tr>
</table>

## Getting Started Paths

### Simulation without a Vehicle

You need only a machine running Ubuntu 22.04: the planning simulation needs no
sensors, GPU or rosbag.

1. **[Software Installation](getting-started/installation/overview.md)** on
   Ubuntu or Jetson
2. **[Verify it](getting-started/installation/verify.md)**: four checks
3. **[Start the tutorial](tutorial/00-what-you-will-build.md)**: drive in
   simulation twice

### Vehicle Build and Driving

1. **[Vehicle Assembly](getting-started/hardware-assembly.md)**
2. **[Software Installation](getting-started/installation/overview.md)**, with
   the `vehicle` profile
3. **[ZED SDK Installation](getting-started/installation/zed-sdk.md)**, if you
   have a ZED camera
4. **[On the Vehicle](./running/on-the-vehicle.md)**: launch, monitor and record

## Documentation Sections

- [**Understanding AutoSDV**](concepts/environment.md): how the software is put
  together; read it with a checkout at hand.
- [**Tutorial**](tutorial/00-what-you-will-build.md): the system in the order a
  vehicle is brought up, from two desk simulations to an autonomous lap.
- [**User Manual**](running/on-the-vehicle.md): reference, by subsystem.
- [**Developer Guide**](guides/development.md): changing AutoSDV for your own
  project.

## Citation

If you use AutoSDV in research or teaching, please cite:

```latex
@misc{autosdv2025,
  author = {Hsiang-Jui Lin, Chi-Sheng Shih},
  title = {AutoSDV: A Software-Defined Vehicle Platform for Research and Education},
  year = {2025},
  institution = {National Taiwan University},
  url = {https://github.com/NEWSLabNTU/AutoSDV},
  note = {Accessed: 2025-04-28}
}
```

## Getting Help

- **Issues**: [GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
- **Source Code**: [GitHub Repository](https://github.com/NEWSLabNTU/AutoSDV)
