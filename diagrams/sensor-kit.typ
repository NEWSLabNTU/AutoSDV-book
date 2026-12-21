// The sensor kit of a car: each device, the driver that turns its packets into a
// ROS 2 message, the processing step, the topic the rest of the stack reads,
// and the per-car calibration that becomes the TF tree.
// Sources: src/tutorial/08-bring-up-sensors.md ("The sensor kit" diagram, the
// Step 4 topic table, Step 5 on /tf_static), checked against the AutoSDV repo.
#import "style.typ": *
#show: setup

#let box2(pos, key, title, sub, name, w: 112pt) = node(pos,
  align(center)[
    #text(9.5pt, weight: "bold", fill: C.at(key).at(0))[#title]
    #if sub != none [ \ #v(-2pt) #text(7.5pt)[#sub] ]
  ],
  width: w, fill: C.at(key).at(1), stroke: 1.1pt + C.at(key).at(0),
  corner-radius: 5pt, inset: 6pt, name: name)

#let topic(pos, t, name, key: "sensing") = node(pos,
  align(left, text(7.5pt, raw(t))), width: 138pt, fill: white, stroke: 0.8pt + C.at(key).at(0),
  corner-radius: 3pt, inset: 5pt, name: name)

#let head(pos, body) = node(pos, text(8pt, weight: "bold", fill: MUTED)[#body], stroke: none)

#diagram(
  spacing: (24pt, 24pt),
  edge-stroke: 1.1pt + LINE,
  label-size: 7.5pt,

  head((0, -0.6), [DEVICE]), head((1, -0.6), [DRIVER]),
  node((2, -0.6), [], width: 26pt, stroke: none), // room for the raw topic labels
  head((3, -0.6), [PROCESSING]), head((4, -0.6), [TOPIC THE STACK READS]),

  box2((0, 0), "hw", [LiDAR], [Robin-W or VLP-16], <lidar>, w: 88pt),
  box2((0, 1.5), "hw", [ZED X Mini], [camera + IMU], <zed>, w: 88pt),
  box2((0, 3), "hw", [hall sensor], [wheel speed], <hall>, w: 88pt),

  box2((1, 0), "sensing", [`seyond_ros_driver`], [or `nebula_ros`], <ld>, w: 104pt),
  box2((1, 1.5), "sensing", [`zed_components`], none, <zd>, w: 104pt),
  box2((1, 3), "vehicle", [`velocity_report`], [vehicle interface], <vr>, w: 104pt),

  box2((3, 0), "sensing", [`passthrough`], [to `base_link`], <pt>, w: 84pt),
  box2((3, 2), "sensing", [`imu_corrector`], none, <ic>, w: 84pt),

  topic((4, 0), "/sensing/lidar/concatenated/\npointcloud", <c>),
  topic((4, 1), "/sensing/camera/zedxm/\nrgb/color/rect/image", <img>),
  topic((4, 2), "/sensing/imu/imu_data", <imu>),
  topic((4, 3), "/vehicle/status/\nvelocity_status", <vel>, key: "vehicle"),

  box2((0.5, 4.2), "autosdv", [`sensor_kit_calibration.yaml`], [per car, in `individual_params`], <cal>, w: 170pt),
  topic((4, 4.2), "/tf_static", <tf>, key: "system"),

  edge(<lidar>, <ld>, "-|>"),
  edge(<zed>, <zd>, "-|>"),
  edge(<hall>, <vr>, "-|>"),
  edge(<ld>, <pt>, "-|>", text(7pt, raw("iv_points or\nvelodyne_points")), label-side: left),
  edge(<pt>, <c>, "-|>"),
  edge(<zd>, (2, 1), <img>, "-|>", text(7pt, raw("rgb/color/rect/image")), label-pos: 0.55, label-side: left),
  edge(<zd>, (2, 2), <ic>, "-|>", text(7pt, raw("imu/data")), label-pos: 0.5, label-side: right),
  edge(<ic>, <imu>, "-|>"),
  edge(<vr>, <vel>, "-|>", stroke: 1.1pt + C.vehicle.at(0)),
  edge(<cal>, <tf>, "-|>", stroke: 1.1pt + C.autosdv.at(0),
    [`base_link` to every sensor frame], label-side: left),
)
