// The Autoware pipeline as AutoSDV runs it: one colour per component, what each
// component is on this car, and the two loops (map in, vehicle status back).
// Sources: concepts/autoware-conventions.md (component table), CLAUDE.md of AutoSDV.
#import "style.typ": *
#show: setup

#let status = (paint: C.vehicle.at(0), thickness: 1.2pt, dash: "dashed")
#let mapline = 1.2pt + C.map.at(0)

#diagram(
  spacing: (34pt, 30pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  comp((1, 0), "map", [Map], sub: [point cloud `.pcd`, lanelet2 `.osm`], name: <map>, w: 150pt),

  comp((0, 1), "sensing", [Sensing], sub: [LiDAR, ZED camera + IMU, \ wheel speed; crop, deskew], name: <sen>, w: 130pt),
  comp((1, 1), "localization", [Localization], sub: [NDT or CUDA NDT + EKF; \ MCL, ArUco], name: <loc>, w: 130pt),
  comp((2, 1), "planning", [Planning], sub: [route, behaviour, \ obstacle stop, speed], name: <pla>, w: 130pt),

  comp((1, 2), "perception", [Perception], sub: [LiDAR clusters, \ CenterPoint, tracking], name: <per>, w: 130pt),

  comp((0, 3), "vehicle", [Vehicle interface], sub: [PCA9685 PWM to \ ESC and servo], name: <veh>, w: 130pt),
  comp((2, 3), "control", [Control], sub: [MPC steering, \ PID speed], name: <con>, w: 130pt),

  edge(<sen>, <loc>, "-|>", [scan, IMU]),
  edge(<loc>, <pla>, "-|>", [pose]),
  edge(<pla>, <con>, "-|>", [trajectory], label-side: left),
  edge(<con>, <veh>, "-|>", [command]),
  edge(<sen>, <per>, "-|>", [points], label-side: right),
  edge(<loc>, <per>, "-|>", [pose], label-side: left),
  edge(<per>, <pla>, "-|>", [objects], label-side: left, label-pos: 0.4),

  edge(<map>, <loc>, "-|>", stroke: mapline),
  edge(<map>, (2, 0), <pla>, "-|>", stroke: mapline),
  edge(<map>, (1.58, 0), (1.58, 2), <per>, "-|>", stroke: mapline),

  edge(<veh>, (0, 2.3), (0.6, 2.3), (0.6, 1.3), (0.75, 1.3), "-|>", stroke: status,
    [wheel speed], label-pos: 0.3, label-side: left),
  edge(<veh>, (0, 3.62), (2, 3.62), <con>, "-|>", stroke: status,
    [speed and steering status], label-side: right),
)
