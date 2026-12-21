<figure style="text-align: center">
	<img src="figures/logo/logo_brand_gray.png" alt="The AutoSDV Project logo">
</figure>

# AutoSDV Documentation

Welcome to the AutoSDV documentation.

The AutoSDV project, namely the *Autoware Software-Defined Vehicle*, features an affordable autonomous driving platform with practical vehicle equipment for educational and research institutes. This project allows you to build a self-driving platform at home and use it in real outdoor road environments. Driven by Autoware, the leading open-source software project for autonomous driving, it gives you great flexibility and extensibility with the vehicle software.

AutoSDV provides a complete stack from hardware specifications to software implementation, offering an accessible entry point into real-world autonomous systems using industry-standard tools and practices.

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

You need a machine running Ubuntu 22.04 and nothing else. The planning
simulation runs without sensors, without a GPU and without a rosbag.

1. **[Software Installation](getting-started/installation/overview.md)**: set up
   the environment on Ubuntu or Jetson
2. **[Verify it](getting-started/installation/verify.md)**: four checks, in
   order of what they prove
3. **[Start the tutorial](tutorial/00-what-you-will-build.md)**: drive in
   simulation twice, and understand what each one teaches
4. **[Understanding AutoSDV](concepts/environment.md)**: the environment, launch
   files and the Autoware pipeline, read against the files you just ran

### Vehicle Build and Driving

1. **[Vehicle Assembly](getting-started/hardware-assembly.md)**: assemble the
   vehicle platform
2. **[Software Installation](getting-started/installation/overview.md)**: with
   the `vehicle` profile
3. **[ZED SDK Installation](getting-started/installation/zed-sdk.md)**: if you
   have a ZED camera
4. **[On the Vehicle](./running/on-the-vehicle.md)**: launch the system,
   monitor, and record data

## Documentation Sections

- [**Understanding AutoSDV**](concepts/environment.md): how the software is put
  together: the environment, launch files, the Autoware pipeline. Each page asks you to
  open a path or run a command, so read it with a checkout at hand.
- [**Tutorial**](tutorial/00-what-you-will-build.md): learn the system in the order a
  vehicle is brought up, from two simulations at a desk to an autonomous lap and an
  obstacle stop on the car.
- [**User Manual**](running/on-the-vehicle.md): the reference, by subsystem: running,
  the vehicle, sensing, localization, planning, control and safety. Look things up
  here.
- [**Developer Guide**](guides/development.md): changing AutoSDV for a project of your
  own: source layout, settings, debugging, adding sensors and estimators.

## Citation

If you use AutoSDV in your research or educational projects, please cite our work using the following BibTeX entry:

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

- **Documentation**: You're reading it!
- **Issues**: [GitHub Issues](https://github.com/NEWSLabNTU/AutoSDV/issues)
- **Source Code**: [GitHub Repository](https://github.com/NEWSLabNTU/AutoSDV)

---

*This documentation is maintained by the AutoSDV project team.*
