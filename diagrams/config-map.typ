// Where AutoSDV's settings live: four places, from the most specific (one car) to
// the whole stack, and Autoware itself, read-only. Paths relative to the AutoSDV clone unless they start with /.
// Sources: AutoSDV tree (src/param/autoware_individual_params/individual_params/config,
// src/sensor_kit/autosdv_sensor_kit_launch, src/vehicle/autosdv_vehicle_launch,
// src/launcher/autosdv_launch/{launch,config}); guides/customizing/settings.md (layers).
#import "style.typ": *
#show: setup

#let f(body) = text(7.6pt, raw(body))
#let d(body) = text(7.6pt, weight: "bold", raw(body))
#let note(body) = text(7.4pt, fill: MUTED)[#body]

#let card(key, n, title, root, body, w: 232pt) = block(
  width: w, fill: C.at(key).at(1), stroke: 1.2pt + C.at(key).at(0), radius: 6pt,
  inset: 8pt, breakable: false,
  stack(spacing: 5pt,
    [#num(n, key: key) #h(3pt) #text(10pt, weight: "bold", fill: C.at(key).at(0))[#title]],
    text(7.8pt, fill: C.at(key).at(0), raw(root)),
    body),
)

#let tree(..rows) = grid(columns: (auto, 1fr), column-gutter: 6pt, row-gutter: 3.5pt, ..rows)

#grid(columns: (auto, auto), column-gutter: 10pt, row-gutter: 10pt,
  card("autosdv", 1, [One car], "src/param/autoware_individual_params/\n  individual_params/config/<vehicle_id>/",
    tree(
      f("autosdv.preset.yaml"), note[sensor suite, models, GNSS: this car's defaults],
      d("autosdv_sensor_kit/"), [],
      f("  sensor_kit_calibration.yaml"), note[where each sensor sits],
      f("  sensors_calibration.yaml"), note[the sensor kit on base_link],
      f("  imu_corrector.param.yaml"), note[IMU bias],
      d("autosdv_vehicle/"), [],
      f("  actuator.param.yaml"), note[ESC and servo PWM points],
      f("  speed_controller.param.yaml"), note[speed controller tuning],
    )),
  card("sensing", 2, [The sensor kit], "src/sensor_kit/autosdv_sensor_kit_launch/",
    tree(
      d("autosdv_sensor_kit_launch/launch/"), [],
      f("  sensing.launch.xml"), note[suites: which drivers start],
      f("  lidar.launch.xml, camera, imu, gnss"), note[one per sensor type],
      f("  pointcloud_preprocessor.launch.py"), note[crop, deskew, concatenate],
      d("autosdv_sensor_kit_launch/config/"), note[driver settings: VLP16, ZED, ...],
      d("autosdv_sensor_kit_description/urdf/"), note[sensor frames (xacro)],
    )),
  card("vehicle", 3, [The vehicle], "src/vehicle/autosdv_vehicle_launch/",
    tree(
      d("autosdv_vehicle_launch/launch/"), [],
      f("  vehicle_interface.launch.xml"), note[actuator, wheel speed, gears],
      d("autosdv_vehicle_interface/params/"), [],
      f("  actuator.yaml"), note[defaults for every car],
      f("  velocity_report.yaml"), note[hall sensor: wheel, magnets],
      d("autosdv_vehicle_description/config/"), [],
      f("  vehicle_info.param.yaml"), note[wheelbase, track, steering limit],
      f("  planning/"), note[planning values for a small car],
    )),
  card("ros", 4, [The stack], "src/launcher/autosdv_launch/",
    tree(
      d("launch/autosdv.launch.yaml"), note[the entry point: `just launch`],
      d("launch/components/"), note[one launch file per component],
      d("config/perception/preset/"), note[perception presets],
      d("config/localization/"), note[presets, NDT, EKF files],
      d("config/planning/, control/"), note[Autoware's planning and control files],
      d("config/system/, map/, ..."), note[every other component],
    )),
)
#v(8pt)
#block(width: 474pt, fill: C.system.at(1), stroke: 1.2pt + C.system.at(0), radius: 6pt, inset: 8pt,
  stack(spacing: 5pt,
   [#num(5, key: "system") #h(3pt) #text(10pt, weight: "bold", fill: C.system.at(0))[Autoware itself] #h(8pt) #text(7.8pt, fill: C.system.at(0), raw("/opt/autoware/1.5.0/"))],
   note[the nodes and their launch packages, and the originals of the files copied into place 4. Read-only: change the copy.]))
