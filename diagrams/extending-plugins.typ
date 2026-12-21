// What planning consumes from perception with perception_preset:=lidar_only: two LiDAR
// detectors merged, tracked and predicted into objects; the obstacle segmentation cloud
// and the occupancy grid beside them; and where your own detector plugs in (dashed).
// Sources: guides/customizing/extending.md (opening section).
#import "style.typ": *
#show: setup

#let topic(pos, body, name: none, w: 130pt) = node(pos, text(7.5pt, raw(body)),
  fill: C.system.at(1), stroke: 0.8pt + C.system.at(0), corner-radius: 3pt,
  inset: 6pt, width: w, name: name)

#let plug = (paint: C.autosdv.at(0), thickness: 1.3pt, dash: "dashed")

#diagram(
  spacing: (26pt, 28pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  comp((0, 1), "sensing", [LiDAR], name: <lidar>, w: 100pt),
  comp((1, 0), "perception", [CenterPoint], name: <cp>, w: 110pt),
  comp((1, 1), "perception", [clustering], name: <cl>, w: 110pt),
  comp((2, 0.5), "perception", [merger], name: <mrg>, w: 100pt),
  topic((3, 0.5), "detection/objects", name: <det>),
  comp((3, 1.5), "perception", [`multi_object_tracker`], name: <trk>, w: 130pt),
  node((2, 2.5), align(center)[#text(10.5pt, weight: "bold", fill: C.autosdv.at(0))[your detector]],
    fill: white, stroke: plug, corner-radius: 6pt, inset: 8pt, width: 100pt, name: <your>),
  comp((3, 2.5), "perception", [prediction], name: <pre>, w: 130pt),
  topic((3, 3.5), "object_recognition/objects", name: <obj>),

  comp((0, 3), "perception", [obstacle segmentation], sub: [pointcloud], name: <seg>, w: 120pt),
  comp((1, 3), "perception", [occupancy grid], name: <og>, w: 110pt),

  comp((1.5, 4.6), "planning", [planning, AEB], name: <pl>, w: 160pt),

  edge(<lidar>, <cp>, "-|>"),
  edge(<lidar>, <cl>, "-|>"),
  edge(<cp>, <mrg>, "-|>"),
  edge(<cl>, <mrg>, "-|>"),
  edge(<mrg>, <det>, "-|>"),
  edge(<det>, <trk>, "-|>"),
  edge(<trk>, <pre>, "-|>"),
  edge(<pre>, <obj>, "-|>"),
  edge(<your>, (2, 1.5), <trk>, "-|>", stroke: plug, text(fill: C.autosdv.at(0))[`DetectedObjects`], label-side: left, label-pos: 0.25),

  edge(<lidar>, <seg>, "-|>"),
  edge(<seg>, <og>, "-|>"),
  edge(<seg>, <pl>, "-|>"),
  edge(<og>, <pl>, "-|>"),
  edge(<obj>, <pl>, "-|>"),
)
