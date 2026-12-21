// How a command reaches the wheels on an AutoSDV car: Autoware's control_cmd,
// the actuator node, the PCA9685 PWM board, ESC and servo; the hall sensor's
// speed coming back; steering_status echoing the command.
// Sources: src/tutorial/09-drive-the-vehicle.md ("How a command reaches the
// wheels" and the hall sensor section: 12 magnets on a rear wheel).
#import "style.typ": *
#show: setup

#let sw(pos, key, title, sub, name, w: 132pt, dash: none) = node(pos,
  align(center)[
    #text(9.5pt, weight: "bold", fill: C.at(key).at(0))[#title]
    #if sub != none [ \ #v(-2pt) #text(7.5pt)[#sub] ]
  ],
  width: w, fill: C.at(key).at(1),
  stroke: (paint: C.at(key).at(0), thickness: 1.1pt, dash: dash),
  corner-radius: 5pt, inset: 6pt, name: name)

// the PCA9685 breakout: a blue board, the chip, a row of servo headers
#let pca = box(width: 96pt, height: 62pt, {
  place(rect(width: 96pt, height: 62pt, radius: 4pt, fill: rgb("#1E3A8A"),
    stroke: 1pt + rgb("#172554")))
  for x in (5pt, 87pt) { for y in (5pt, 53pt) {
    place(dx: x, dy: y, circle(radius: 2pt, fill: white, stroke: 0.5pt + rgb("#94A3B8")))
  } }
  place(dx: 34pt, dy: 9pt, rect(width: 28pt, height: 18pt, radius: 1pt, fill: rgb("#111827")))
  place(dx: 34pt, dy: 30pt, box(width: 28pt, align(center, text(6.5pt, fill: white, weight: "bold")[PCA9685])))
  for i in range(8) {
    let x = 12pt + i * 9.5pt
    place(dx: x, dy: 42pt, rect(width: 5pt, height: 5pt, fill: rgb("#FACC15"), stroke: 0.4pt + rgb("#713F12")))
    place(dx: x, dy: 48pt, rect(width: 5pt, height: 3pt, fill: rgb("#111827")))
  }
  place(dx: 13pt, dy: 52pt, text(5.5pt, fill: rgb("#FDE68A"))[0])
  place(dx: 22.5pt, dy: 52pt, text(5.5pt, fill: rgb("#FDE68A"))[1])
})

// a rear wheel with its 12 magnets, read by the KY-003
#let wheel = box(width: 50pt, height: 50pt, {
  place(circle(radius: 25pt, fill: rgb("#37474F")))
  place(dx: 8pt, dy: 8pt, circle(radius: 17pt, fill: rgb("#CFD8DC"), stroke: 0.6pt + rgb("#78909C")))
  for i in range(12) {
    let a = i * 30deg
    place(dx: 25pt + 12pt * calc.cos(a) - 1.8pt, dy: 25pt + 12pt * calc.sin(a) - 1.8pt,
      circle(radius: 1.8pt, fill: C.control.at(0)))
  }
  place(dx: 21pt, dy: 21pt, circle(radius: 4pt, fill: rgb("#90A4AE")))
})

#let tlabel(t) = text(7.5pt, raw(t))
#let orange = 1.2pt + C.vehicle.at(0)

#diagram(
  spacing: (46pt, 40pt),
  edge-stroke: 1.2pt + LINE,
  label-size: 7.5pt,

  // software, on the car's computer
  sw((0, 0), "control", [`vehicle_cmd_gate`], [(or a test tool)], <gate>),
  sw((0, 1), "vehicle", [`actuator_node`], [`AckermannSpeedPID` + steering], <act>, w: 150pt),
  sw((0, 3), "vehicle", [`velocity_report_node`], [publishes \ `/vehicle/status/velocity_status`], <vr>, w: 150pt),
  sw((-1, 1), "vehicle", [`steering_status_node`], [publishes \ `/vehicle/status/steering_status`], <ss>, w: 150pt, dash: "dashed"),
  sw((-1, 3), "autoware", [Autoware], [EKF, controller], <aw>, w: 100pt),

  // hardware
  node((1, 1), pca, stroke: none, inset: 0pt, name: <pca>),
  sw((2, 1), "hw", [steering \ servo], none, <servo>, w: 70pt),
  sw((1, 2), "hw", [ESC], none, <esc>, w: 70pt),
  sw((2, 2), "hw", [motor], none, <mot>, w: 70pt),
  node((1.5, 3), grid(columns: 2, gutter: 7pt, align: horizon,
      wheel,
      align(left)[#text(9.5pt, weight: "bold", fill: C.hw.at(0))[KY-003 hall sensor] \
        #text(7.5pt)[12 magnets on a rear wheel \ GPIO pin 16]]),
    fill: C.hw.at(1), stroke: 1.1pt + C.hw.at(0), corner-radius: 5pt, inset: 6pt, name: <hall>),

  edge(<gate>, <act>, "-|>", tlabel("/control/command/control_cmd"), label-side: right),
  edge(<act>, <pca>, "-|>", align(center)[I2C bus 7 \ `0x40` \ 60 Hz], label-side: left),
  edge(<pca>, <servo>, "-|>", [channel 1], label-side: left),
  edge(<pca>, <esc>, "-|>", [channel 0], label-side: right),
  edge(<esc>, <mot>, "-|>"),
  edge(<hall>, <vr>, "-|>", stroke: orange),
  edge(<vr>, <act>, "-|>", stroke: orange),
  edge(<vr>, <aw>, "-|>", stroke: orange),
  edge(<act>, <ss>, "-|>", align(center)[command \ echoed], label-side: right,
    stroke: (paint: LINE, thickness: 1.2pt, dash: "dashed")),
)
