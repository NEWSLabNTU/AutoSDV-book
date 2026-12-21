// Where a terminal's ROS 2 environment comes from: three setup files, each on top
// of the one below, and AutoSDV's .envrc (direnv) that loads them for you.
// Sources: AutoSDV .envrc (sources /opt/autoware/1.5.0/setup.bash, then
// install/setup.bash; sets RMW_IMPLEMENTATION and CYCLONEDDS_URI; CUDA on PATH),
// concepts/environment.md (Autoware's setup.bash sources ROS 2 first).
#import "style.typ": *
#show: setup

#let layer(key, file, adds, w: 300pt) = block(
  width: w, fill: C.at(key).at(1), stroke: 1.2pt + C.at(key).at(0), radius: 6pt,
  inset: (x: 10pt, y: 7pt),
  grid(columns: (1fr,), row-gutter: 3pt,
    text(9.5pt, weight: "bold", fill: C.at(key).at(0), raw(file)),
    text(8pt)[#adds]),
)

#let up = align(center, text(8pt, fill: MUTED)[▲ sources the one below first])
#let on = align(center, text(8pt, fill: MUTED)[▲ built on top of the one below])

#grid(columns: (auto, 40pt, auto), align: horizon,
  stack(spacing: 4pt,
    layer("autosdv", "~/AutoSDV/install/setup.bash",
      [AutoSDV's packages: `autosdv_launch`, the sensor kit, the vehicle interface. \ Exists after `just build`.]),
    on,
    layer("autoware", "/opt/autoware/1.5.0/setup.bash",
      [Autoware's packages, prebuilt: `autoware_launch`, planning, control, ...]),
    up,
    layer("ros", "/opt/ros/humble/setup.bash",
      [ROS 2 itself: the `ros2` command, `rclpy`, launch, rosbag.]),
  ),
  align(center, text(9pt, fill: C.system.at(0), weight: "bold")[◀ \ loads]),
  block(width: 160pt, fill: C.system.at(1), stroke: (paint: C.system.at(0), thickness: 1.2pt, dash: "dashed"),
    radius: 6pt, inset: 10pt, stack(spacing: 6pt,
      text(10pt, weight: "bold", fill: C.system.at(0))[`.envrc` (direnv)],
      text(8pt)[Entering `~/AutoSDV` loads all three for you, and also:],
      text(8pt)[• the middleware: `RMW_IMPLEMENTATION` = CycloneDDS, limited to this computer by the repository's `cyclonedds.xml`],
      text(8pt)[• the CUDA toolkit on `PATH`],
      text(8pt)[Leaving the folder unloads it.],
    )),
)
