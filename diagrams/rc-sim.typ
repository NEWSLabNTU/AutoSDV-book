// What `just sim rc` runs: Autoware's planning and control and the car's own vehicle
// interface, unchanged, against a model of the car that closes the loop.
// Sources: AutoSDV autosdv_rc_sim/launch/rc_sim.launch.xml (header and includes).
#import "style.typ": *
#show: setup

#diagram(
  spacing: (56pt, 62pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  comp((0, 0), "planning", [Planning], sub: [your goal in RViz, \ Autoware's planner], name: <pla>, w: 128pt),
  comp((1, 0), "control", [Control], sub: [MPC steering, \ PID speed], name: <con>, w: 128pt),
  comp((2, 0), "vehicle", [actuator], sub: [the car's node: safety shell, \ speed controller], name: <act>, w: 142pt),

  comp((0, 1), "map", [Track], sub: [lanelet2 map, \ `track:=`], name: <trk>, w: 128pt),
  comp((1, 1), "vehicle", [velocity_report], sub: [the car's node: \ hall edges to speed], name: <vel>, w: 128pt),
  comp((2, 1), "hw", [Car model], sub: [ESC, motor, battery, tyres, \ hall sensor, IMU], name: <car>, w: 142pt),

  edge(<trk>, <pla>, "-|>", stroke: 1.2pt + C.map.at(0)),
  edge(<pla>, <con>, "-|>", [trajectory]),
  edge(<con>, <act>, "-|>", [command]),
  edge(<act>, <car>, "-|>", [PWM counts], label-side: left),
  edge(<car>, <vel>, "-|>", [hall edges], label-side: right),
  edge(<vel>, <con>, "-|>", [wheel speed], label-side: left),
  edge(<vel>, <act>, "-|>", [measured speed], label-side: right, label-pos: 0.42),
  edge(<car>, (2, 1.5), (-0.72, 1.5), (-0.72, 0), <pla>, "-|>",
    stroke: (paint: C.hw.at(0), thickness: 1.2pt, dash: "dashed"),
    [true pose, IMU and the simulated clock], label-pos: 0.36, label-side: right),
)
