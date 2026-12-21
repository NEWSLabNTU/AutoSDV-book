// The two simulations of the tutorial against the Autoware pipeline: which
// components run for real and which are replaced, and by what.
// Sources: src/tutorial/00-what-you-will-build.md ("The two simulations" table
// and "What each exercises"), the pipeline order of concepts/autoware-conventions.md.
#import "style.typ": *
#show: setup

#let hatch = pattern(size: (6pt, 6pt), {
  place(rect(width: 6pt, height: 6pt, fill: rgb("#F5F5F5")))
  place(line(start: (0pt, 6pt), end: (6pt, 0pt), stroke: 0.5pt + rgb("#CFD8DC")))
})

#let W = 74pt
#let H = 38pt

#let real(key, title) = box(width: W, height: H, fill: C.at(key).at(1),
  stroke: 1.2pt + C.at(key).at(0), radius: 6pt, inset: 4pt,
  align(center + horizon, text(9pt, weight: "bold", fill: C.at(key).at(0))[#title]))

#let off(title) = box(width: W, height: H, fill: hatch,
  stroke: (paint: rgb("#B0BEC5"), thickness: 1pt, dash: "dashed"), radius: 6pt, inset: 4pt,
  align(center + horizon, text(9pt, weight: "bold", fill: rgb("#90A4AE"))[#title]))

// a note under a span of grid columns, with a bracket line
#let under(n, body, key: "system", dashed: false) = grid.cell(colspan: 2 * n - 1, {
  line(length: 100%, stroke: (paint: C.at(key).at(0), thickness: 1pt,
    dash: if dashed { "dashed" } else { none }))
  v(-3pt)
  align(center, text(7.5pt, fill: INK)[#body])
})

#let arr = align(center + horizon, text(11pt, fill: LINE)[→])

#let sim(title, key, sub, row, notes) = block(width: 100%,
  stroke: 1pt + C.at(key).at(0), radius: 6pt, inset: 9pt, {
  text(10pt, weight: "bold", fill: C.at(key).at(0))[#title]
  h(6pt)
  text(8pt, fill: MUTED)[#sub]
  v(2pt)
  grid(columns: (W, 12pt) * 5 + (W,), row-gutter: 5pt,
    ..row.intersperse(arr),
    ..notes.intersperse([]))
})

#block(width: 524pt, stack(spacing: 8pt,
  sim([Planning simulation], "planning", [teaches the planning component],
    (off[Sensing], off[Localization], off[Perception],
     real("planning", [Planning]), real("control", [Control]), off[Vehicle]),
    (
      under(3, [replaced by *your mouse*: \ you place the vehicle (the pose is given) and the dummy cars], dashed: true),
      under(2, [run for real], key: "planning"),
      under(1, [a kinematic \ model], dashed: true),
    )),
  sim([Logging simulation], "localization", [what a real drive looks like],
    (real("sensing", [Sensing]), real("localization", [Localization]), real("perception", [Perception]),
     real("planning", [Planning]), real("control", [Control]), off[Vehicle]),
    (
      under(1, [fed from a \ recorded rosbag], key: "sensing"),
      under(4, [run for real: the pose is *estimated* from LiDAR against the map; \ objects are *detected*, imperfectly], key: "localization"),
      under(1, [no vehicle \ interface], dashed: true),
    )),
  align(center, {
    box(width: 26pt, height: 12pt, fill: C.planning.at(1), stroke: 1pt + C.planning.at(0), radius: 3pt)
    h(4pt); text(8pt)[runs for real]
    h(16pt)
    box(width: 26pt, height: 12pt, fill: hatch, stroke: (paint: rgb("#B0BEC5"), thickness: 1pt, dash: "dashed"), radius: 3pt)
    h(4pt); text(8pt)[replaced]
    h(16pt)
    text(8pt, fill: MUTED)[Neither drives a physical vehicle.]
  }),
))
