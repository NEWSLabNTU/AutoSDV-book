// How a site's three map files relate: SLAM turns a recorded drive into the
// point cloud; the occupancy grid is a height slice of it and the lanelet2 map
// is drawn over it by hand; each file has its own consumer.
// Source: src/guides/maps.md ("Map Artefact Relationships").
#import "style.typ": *
#show: setup

#let file(pos, title, sub, name) = comp(pos, "map", raw(title), sub: sub, w: 150pt, name: name)
#let user(pos, key, title, name) = comp(pos, key, title, w: 104pt, name: name)

#diagram(
  spacing: (78pt, 30pt),
  edge-stroke: 1.1pt + LINE,
  label-size: 8pt,

  comp((0, 0), "sensing", [a recorded drive], sub: [LiDAR + IMU rosbag], w: 112pt, name: <bag>),
  file((1, 0), "pointcloud_map.pcd", [the survey], <pcd>),
  file((2, -1), "occupancy_grid.pgm/.yaml", [a height slice of the cloud], <grid>),
  file((2, 1), "lanelet2_map.osm", [lanes, drawn by a person], <osm>),

  user((3, -1), "localization", [`mcl`], <mcl>),
  user((3, 0), "localization", [`ndt` / `cuda_ndt`], <ndt>),
  user((3, 1), "planning", [planning], <plan>),

  edge(<bag>, <pcd>, [SLAM (GLIM)], ..flow, label-side: left),
  edge(<pcd>, (1, -1), <grid>, [slice a height band], ..flow, label-side: left, label-pos: 0.72),
  edge(<pcd>, (1, 1), <osm>, [drawn over it by hand], ..flow, label-side: right, label-pos: 0.72),
  edge(<grid>, <mcl>, [matched by], ..flow, stroke: (dash: "dashed")),
  edge(<pcd>, <ndt>, [matched by], ..flow, stroke: (dash: "dashed")),
  edge(<osm>, <plan>, [followed by], ..flow, stroke: (dash: "dashed")),
)
