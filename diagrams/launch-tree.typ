// What `just launch vehicle_id:=my_car` starts: the include tree of
// autosdv.launch.yaml, coloured by component.
// Sources: AutoSDV src/launcher/autosdv_launch/launch/autosdv.launch.yaml
// and autoware.launch.xml, both in autosdv_launch/launch, and launch/components/.
#import "style.typ": *
#show: setup

#let file(body) = text(8pt, raw(body))

#let row(key, title, f, note: none) = block(
  width: 100%, fill: C.at(key).at(1), stroke: (left: 3pt + C.at(key).at(0)),
  inset: (x: 7pt, y: 5pt), radius: (right: 4pt),
  grid(columns: (92pt, 1fr), gutter: 6pt,
    text(9pt, weight: "bold", fill: C.at(key).at(0))[#title],
    [#file(f) #if note != none [ \ #text(8pt, fill: MUTED)[#note]]]),
)

#let group(title, body, key: "system") = block(
  width: 100%, stroke: 1pt + C.at(key).at(0), radius: 6pt, inset: 7pt,
  [#text(8pt, weight: "bold", fill: C.at(key).at(0))[#title] #v(1pt) #body],
)

#block(width: 470pt)[
  #align(center, box(fill: C.autosdv.at(0), inset: (x: 10pt, y: 6pt), radius: 5pt,
    text(10pt, fill: white, weight: "bold")[`just launch vehicle_id:=my_car`]))
  #v(-6pt)
  #align(center, text(14pt, fill: LINE)[↓])
  #v(-6pt)
  #group(key: "autosdv", [autosdv.launch.yaml, read top to bottom; the command line wins over every default], stack(spacing: 4pt,
    row("autosdv", [1  the car], "individual_params/config/my_car/autosdv.preset.yaml",
      note: [defaults for this car: sensor suite, vehicle and sensor model, GNSS]),
    row("autosdv", [2  presets], "config/perception/preset/lidar_only_preset.yaml  (+ localization)",
      note: [perception_preset:=, localization_preset:= pick another file]),
    group(key: "autoware", [3  autoware.launch.xml: one include per component], stack(spacing: 3pt,
      row("vehicle", [vehicle], "tier4_vehicle_launch → autosdv_vehicle_launch",
        note: [vehicle interface: PWM to ESC and servo, wheel speed; the car's actuator.param.yaml]),
      row("sensing", [sensing], "tier4_sensing_component → autosdv_sensor_kit_launch",
        note: [LiDAR, ZED, IMU drivers and preprocessing; the car's sensor_kit_calibration.yaml]),
      row("map", [map], "tier4_map_component.launch.xml", note: [map_path:= the folder with the .pcd and .osm]),
      row("localization", [localization], "tier4_localization_component.launch.xml",
        note: [pose_source:= cuda_ndt, ndt, mcl, ...]),
      row("perception", [perception], "tier4_perception_component.launch.xml",
        note: [perception_mode and the rest of the perception preset]),
      row("planning", [planning], "tier4_planning_component.launch.xml",
        note: [small-car values from autosdv_vehicle_description/config/planning/]),
      row("control", [control], "tier4_control_component.launch.xml",
        note: [path following and speed control, then the command gate]),
      row("system", [system, API], "tier4_system_component, tier4_autoware_api_component"),
    )),
    row("planning", [4  speed limit], "autosdv_speed_limit", note: [use_speed_limit:=, on by default: 3 km/h as shipped]),
    row("system", [5  monitor], "autosdv_system_monitor.launch.yaml", note: [a topic dashboard in the browser; play_launch serves its own web UI on port 8081]),
  ))
]
