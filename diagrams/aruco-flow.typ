// ArUco localization feeding the waypoint path tracker: camera fixes from the
// marker map and wheel/gyro odometry fused in the EKF, then pure pursuit along
// the taped route to the vehicle interface.
// Sources: tutorial/16-aruco-waypoint-pursuit.md (How the car localizes here).
#import "style.typ": *
#show: setup

#let topic(pos, body, name: none) = node(pos, text(7.5pt, raw(body)),
  fill: C.system.at(1), stroke: 0.8pt + C.system.at(0), corner-radius: 3pt,
  inset: 6pt, width: 130pt, name: name)

#diagram(
  spacing: (30pt, 26pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  comp((0, 0), "map", [marker map], sub: [lanelet2 `pose_marker` \ per board], name: <map>, w: 125pt),
  comp((0, 1), "sensing", [ZED X Mini], sub: [left image 15 Hz + IMU], name: <zed>, w: 125pt),
  comp((0, 2), "sensing", [hall sensor], sub: [wheel speed], name: <hall>, w: 125pt),

  comp((1, 0), "localization", [`ar_tag_based_localizer`], sub: [board → pose fix], name: <loc>, w: 150pt),
  comp((1, 2), "localization", [`gyro_odometer`], name: <odo>, w: 150pt),
  comp((2, 1), "localization", [EKF], name: <ekf>, w: 90pt),

  topic((2, 2), "/localization/kinematic_state", name: <kin>),
  comp((1, 3), "autosdv", [`path.csv`], sub: [the taped route], name: <path>, w: 150pt),
  comp((2, 3), "control", [path tracker], sub: [pure pursuit + speed], name: <trk>, w: 130pt),
  comp((2, 4), "vehicle", [vehicle interface], sub: [`AckermannSpeedPID`], name: <veh>, w: 130pt),

  edge(<map>, <loc>, "-|>"),
  edge(<zed>, <loc>, "-|>", [image], label-side: left, label-pos: 0.4),
  edge(<zed>, <odo>, "-|>", [IMU], label-side: right, label-pos: 0.4),
  edge(<hall>, <odo>, "-|>"),
  edge(<loc>, <ekf>, "-|>"),
  edge(<odo>, <ekf>, "-|>"),
  edge(<ekf>, <kin>, "-|>"),
  edge(<kin>, <trk>, "-|>"),
  edge(<path>, <trk>, "-|>"),
  edge(<trk>, <veh>, "-|>"),
)
