// The frames of the LiDAR-camera calibration: which transforms are known, which one
// we compute, and what LCTK solves (dashed). The triads show why the optical frame
// differs from the camera link: x forward, z up vs z forward, x right, y down.
// Sources: tutorial/10-lidar-camera-calibration.md (frame tree, sensor_kit_calibration.yaml).
#import "style.typ": *
#show: setup

#let AX = (x: rgb("#E53935"), y: rgb("#43A047"), z: rgb("#1E88E5"))

// a small axis triad; dirs maps an axis name to a 2-D unit direction on the page
// (forward, into the page, is drawn as an oblique up-right diagonal)
#let triad(title, dirs, L: 20pt) = box(width: 96pt, height: 86pt, {
  let o = (48pt, 50pt)
  for (ax, d) in dirs {
    let e = (o.at(0) + d.at(0) * L, o.at(1) + d.at(1) * L)
    place(line(start: o, end: e, stroke: 1.6pt + AX.at(ax)))
    place(dx: e.at(0) - 2.5pt, dy: e.at(1) - 2.5pt, circle(radius: 2.5pt, fill: AX.at(ax), stroke: none))
    place(dx: o.at(0) + d.at(0) * (L + 9pt) - 3pt, dy: o.at(1) + d.at(1) * (L + 9pt) - 5pt,
      text(8.5pt, weight: "bold", fill: AX.at(ax))[#ax])
  }
  place(dx: o.at(0) - 2pt, dy: o.at(1) - 2pt, circle(radius: 2pt, fill: INK))
  place(dx: 0pt, dy: 4pt, box(width: 96pt, align(center, text(7.5pt, fill: MUTED)[#title])))
})

#let fwd = (0.62, -0.62)
#let triad-link = triad([x forward, z up], (x: fwd, y: (-1, 0), z: (0, -1)))
#let triad-opt = triad([z forward, x right, y down], (z: fwd, x: (1, 0), y: (0, 1)))

#let solve = (paint: C.autosdv.at(0), thickness: 1.3pt, dash: "dashed")

#diagram(
  spacing: (22pt, 38pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  comp((1, 0), "system", [`sensor_kit_base_link`], name: <base>, w: 150pt),
  comp((0, 1), "sensing", [LiDAR frame], name: <lidar>, w: 110pt),
  comp((2, 1), "perception", [`zedxm_camera_link`], name: <cam>, w: 140pt),
  comp((2, 2), "perception", [`zedxm_left_camera_` \ `frame_optical`], name: <opt>, w: 140pt),

  node((3, 1), triad-link, shape: rect, stroke: 0.6pt + LINE, corner-radius: 4pt, inset: 3pt, name: <t1>),
  node((3, 2), triad-opt, shape: rect, stroke: 0.6pt + LINE, corner-radius: 4pt, inset: 3pt, name: <t2>),
  edge(<cam>, <t1>, stroke: (paint: LINE, thickness: 0.8pt, dash: "dotted")),
  edge(<opt>, <t2>, stroke: (paint: LINE, thickness: 0.8pt, dash: "dotted")),

  edge(<base>, <lidar>, "-|>", [known LiDAR pose (YAML)], label-side: right),
  edge(<base>, <cam>, "-|>", [camera pose: \ *what we compute*], label-side: left),
  edge(<cam>, <opt>, "-|>", [fixed ZED offset], label-side: left),
  edge(<lidar>, (0, 2), <opt>, "-|>", stroke: solve,
    text(fill: C.autosdv.at(0))[LCTK result: LiDAR → camera optical], label-side: right, label-pos: 0.7),
)
