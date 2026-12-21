// How a box in front of the car becomes a stop: LiDAR points through perception to
// the motion velocity planner's obstacle_stop, with AEB in control reading the raw
// obstacle points as a second, independent path.
// Sources: tutorial/14-stop-for-an-obstacle.md (Step 1).
#import "style.typ": *
#show: setup

// a topic: a small grey chip-like node
#let topic(pos, body, name: none) = node(pos, text(7.5pt, raw(body)),
  fill: C.system.at(1), stroke: 0.8pt + C.system.at(0), corner-radius: 3pt,
  inset: 5pt, width: 128pt, name: name)

#diagram(
  spacing: (26pt, 46pt),
  edge-stroke: 1.2pt + LINE,

  comp((0, 0), "sensing", [LiDAR], sub: [`/sensing/lidar/...`], name: <lidar>, w: 120pt),
  comp((1, 0), "perception", [obstacle segmentation], sub: [ground filter, crop, \ compare with the map], name: <seg>, w: 130pt),
  topic((2, 0), "/perception/obstacle_segmentation/pointcloud", name: <pc>),

  comp((2, 1), "perception", [clustering], sub: [UNKNOWN objects], name: <clu>, w: 128pt),
  comp((1, 1), "perception", [tracking, prediction], name: <trk>, w: 130pt),
  topic((0, 1), "/perception/object_recognition/objects", name: <obj>),

  comp((0, 2), "planning", [motion velocity planner], sub: [`obstacle_stop`], name: <stop>, w: 130pt),
  node((1, 2), align(center, text(8.5pt)[trajectory with \ *speed 0* before the box]),
    fill: C.planning.at(1), stroke: (paint: C.planning.at(0), thickness: 1pt, dash: "dashed"),
    corner-radius: 6pt, inset: 8pt, width: 130pt, name: <traj>),
  comp((2, 2), "control", [AEB in control], sub: [raw points on the path], name: <aeb>, w: 128pt),

  edge(<lidar>, <seg>, "-|>"),
  edge(<seg>, <pc>, "-|>"),
  edge(<pc>, <clu>, "-|>"),
  edge(<clu>, <trk>, "-|>"),
  edge(<trk>, <obj>, "-|>"),
  edge(<obj>, <stop>, "-|>"),
  edge(<stop>, <traj>, "-|>"),
  edge(<pc>, (3, 0), (3, 2), <aeb>, "-|>", stroke: 1.2pt + C.control.at(0)),
)
