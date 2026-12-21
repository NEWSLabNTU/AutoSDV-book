// Shared look for every book diagram: one colour per Autoware component, so a
// colour means the same thing on every page. Rendered by scripts/build-diagrams.py
// (`just diagrams`) to src/figures/diagrams/<name>.webp.
//
// Pinned to fletcher 0.5.5: the newest release that runs on typst 0.12.
#import "@preview/fletcher:0.5.5" as fletcher: diagram, node, edge

#let INK = rgb("#263238")
#let MUTED = rgb("#607D8B")
#let LINE = rgb("#90A4AE")
#let PAPER = white

// component colours: (strong, tint)
#let C = (
  sensing:      (rgb("#1E88E5"), rgb("#E3F2FD")),
  localization: (rgb("#43A047"), rgb("#E8F5E9")),
  perception:   (rgb("#8E24AA"), rgb("#F3E5F5")),
  planning:     (rgb("#FB8C00"), rgb("#FFF3E0")),
  control:      (rgb("#E53935"), rgb("#FFEBEE")),
  vehicle:      (rgb("#6D4C41"), rgb("#EFEBE9")),
  map:          (rgb("#00897B"), rgb("#E0F2F1")),
  system:       (rgb("#546E7A"), rgb("#ECEFF1")),
  autosdv:      (rgb("#3949AB"), rgb("#E8EAF6")),
  ros:          (rgb("#22314E"), rgb("#E6EAF2")),
  autoware:     (rgb("#0F6FB0"), rgb("#E1EFF9")),
  hw:           (rgb("#455A64"), rgb("#F1F3F4")),
)

#let setup(body) = {
  set page(width: auto, height: auto, margin: 10pt, fill: PAPER)
  set text(font: "Liberation Sans", size: 10pt, fill: INK)
  show raw: set text(font: "Liberation Mono", size: 0.92em)
  body
}

// a component box: bold title, optional small lines under it
#let comp(pos, key, title, sub: none, w: 118pt, name: none, h: auto) = node(
  pos,
  align(center)[
    #text(10.5pt, weight: "bold", fill: C.at(key).at(0))[#title]
    #if sub != none [ \ #v(-2pt) #text(8pt, fill: INK)[#sub] ]
  ],
  width: w, height: h, fill: C.at(key).at(1), stroke: 1.2pt + C.at(key).at(0),
  corner-radius: 6pt, inset: 8pt, name: name,
)

// a small grey chip for data or files on an edge or beside a box
#let chip(body, key: "system") = box(
  fill: C.at(key).at(1), stroke: 0.6pt + C.at(key).at(0),
  inset: (x: 4pt, y: 2pt), radius: 3pt, text(7.5pt, fill: INK)[#body],
)

// a numbered badge
#let num(n, key: "autosdv") = box(
  fill: C.at(key).at(0), inset: (x: 4pt, y: 2pt), radius: 3pt,
  text(8pt, fill: white, weight: "bold")[#n],
)

#let flow = (stroke: 1.1pt + LINE, marks: "-|>")
