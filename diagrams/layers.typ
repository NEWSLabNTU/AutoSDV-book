// The software layers of an AutoSDV machine, bottom to top, and how each arrives.
// Sources: concepts/environment.md (binary Autoware under a source workspace),
// AutoSDV versions.yaml (Autoware 1.5.0, ROS 2 Humble, JetPack 6.2.2 floor).
#import "style.typ": *
#show: setup

#let layer(key, title, what, how, path, h: 40pt) = grid(
  columns: (150pt, 230pt, 120pt),
  gutter: 0pt,
  block(width: 100%, height: h, fill: C.at(key).at(0), inset: 8pt,
    radius: (left: 6pt),
    align(horizon, text(10.5pt, weight: "bold", fill: white)[#title])),
  block(width: 100%, height: h, fill: C.at(key).at(1), inset: 8pt,
    stroke: (top: 1pt + C.at(key).at(0), bottom: 1pt + C.at(key).at(0)),
    align(horizon, text(8.5pt)[#what])),
  block(width: 100%, height: h, fill: white, inset: 8pt,
    stroke: 1pt + C.at(key).at(0), radius: (right: 6pt),
    align(horizon, text(8pt, fill: MUTED)[#how \ #raw(path)])),
)

#block(width: 500pt, stack(spacing: 5pt,
  grid(columns: (150pt, 230pt, 120pt),
    text(8pt, weight: "bold", fill: MUTED)[LAYER],
    pad(left: 8pt, text(8pt, weight: "bold", fill: MUTED)[WHAT IT GIVES YOU]),
    pad(left: 8pt, text(8pt, weight: "bold", fill: MUTED)[HOW IT ARRIVES])),
  layer("autosdv", [AutoSDV workspace],
    [launch files, sensor kit, vehicle interface, per-car settings (`individual_params`), presets, CUDA NDT, tools],
    [compiled by you: `just build`], "~/AutoSDV/install"),
  layer("autoware", [Autoware 1.5.0],
    [sensing, localization, perception, planning and control stacks; RViz plugins; message types],
    [Debian packages, prebuilt], "/opt/autoware/1.5.0"),
  layer("ros", [ROS 2 Humble],
    [nodes, topics, services, parameters, launch, TF, rosbag, the DDS middleware],
    [Debian packages], "/opt/ros/humble"),
  layer("hw", [Ubuntu 22.04 + NVIDIA],
    [CUDA, cuDNN, TensorRT for the GPU stages; on the car JetPack 6.2.2 or newer],
    [the host image], "JetPack / apt"),
  v(2pt),
  align(center, text(8pt, fill: MUTED)[
    `source install/setup.bash` finds all four layers; `.envrc` (direnv) also selects the middleware.
  ]),
))
