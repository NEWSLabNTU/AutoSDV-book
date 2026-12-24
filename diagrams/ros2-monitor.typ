// Chapter 7's package: a recorded drive feeds vehicle_monitor, which publishes
// three statistics to a dashboard node and answers a reset service.
// Sources: src/tutorial/07-ros2-instrumenting-a-drive.md ("What you build":
// node, topic, type and parameter tables).
#import "style.typ": *
#show: setup

#let tname(t, ty) = box(fill: white, inset: (x: 3pt, y: 2pt), radius: 2pt,
  align(left, text(7.5pt)[#raw(t) \ #text(fill: MUTED)[#ty]]))

#let nodebox(pos, key, title, body, name, w: 170pt) = node(pos,
  align(center)[
    #text(10.5pt, weight: "bold", fill: C.at(key).at(0))[#title]
    #if body != none [ \ #v(-2pt) #text(8pt)[#body] ]
  ],
  width: w, fill: C.at(key).at(1), stroke: 1.2pt + C.at(key).at(0),
  corner-radius: 6pt, inset: 8pt, name: name)

#diagram(
  spacing: (90pt, 46pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  nodebox((0, 0), "system", [recorded drive], [`drive_bag/`, played by `ros2 bag play`], <bag>),
  nodebox((0, 1), "autosdv", [`vehicle_monitor`],
    [distance, max speed, seconds over threshold \
     #v(1pt) #chip[`speed_threshold`] #chip[`publish_rate_hz`] #chip[`window_seconds`]], <mon>, w: 220pt),
  nodebox((0, 2), "autosdv", [`dashboard`], [prints a table in the terminal], <dash>),
  nodebox((1, 1), "system", [`ros2 service call`], none, <call>, w: 120pt),

  edge((-0.28, 0), (-0.28, 1), "-|>",
    tname("/localization/kinematic_state", "nav_msgs/msg/Odometry"), label-side: right),
  edge((0.28, 0), (0.28, 1), "-|>",
    tname("/vehicle/status/velocity_status", "autoware_vehicle_msgs/msg/VelocityReport"), label-side: left),
  edge(<mon>, <dash>, "-|>",
    tname("/drive_monitor/distance\n/drive_monitor/max_speed\n/drive_monitor/seconds_over", "std_msgs/msg/Float32, each"), label-side: left),
  edge(<call>, <mon>, "-|>",
    tname("~/reset", "std_srvs/srv/Trigger"), label-side: left),
)
