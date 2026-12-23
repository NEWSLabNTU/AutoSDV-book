# GNSS Sensors

Configuration of the GNSS receivers. GNSS is off on every car by default; turn it on with
`use_gnss:=true`. Without it you give the initial pose in RViz.

| `gnss_receiver` | Receiver | RTK | Fix topic |
|---|---|---|---|
| `ublox` | u-blox ZED-F9R (SimpleRTK2B Fusion) | yes, about 2 cm | `/sensing/gnss/ublox/nav_sat_fix` |
| `septentrio` | Septentrio mosaic-X5 | yes, about 2 cm | `/sensing/gnss/septentrio/nav_sat_fix` |
| `garmin` | Garmin GPS 18x | no, about 3-5 m | `/sensing/gnss/garmin/fix` |

`autoware_gnss_poser` turns the fix into a pose in the map frame, on
`/sensing/gnss/pose` and `/sensing/gnss/pose_with_covariance`.

The launch files are `gnss.launch.xml` and `ntrip.launch.xml` in
[`src/sensor_kit/autosdv_sensor_kit_launch/autosdv_sensor_kit_launch/launch/`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764/autosdv_sensor_kit_launch/launch).

## u-blox ZED-F9R

| | |
|---|---|
| Connection | USB, as `/dev/ublox-gps` |
| Device rule | `./setup.sh --run --only ublox-udev`; log out and in again afterwards |
| Driver | `ublox_gps` |
| Settings | `config/zed_f9r_rover.yaml` in the same package: 10 Hz, rover mode, frame `gnss_base_link` |
| Antenna | on the highest point, with a clear view of the sky |

### RTK Corrections

The NTRIP client receives RTCM corrections over the internet and passes them to the
receiver. It starts with `gnss_receiver:=ublox` and GNSS on, unless `use_ntrip:=false`.

| `ntrip.launch.xml` argument | Default |
|---|---|
| `host`, `port` | `210.241.63.193`, `81` (e-GNSS Taiwan VRS) |
| `mountpoint` | `Taiwan` |
| `username`, `password` | `FIXME`: set your own account here, and do not commit it |

| Topic | Content |
|---|---|
| `/sensing/gnss/ublox/nmea_sentence` | the receiver's position, sent to the service |
| `/sensing/gnss/ntrip/rtcm` | corrections, about 1 Hz |
| `/sensing/gnss/ublox/rxmrtcm` | whether the receiver accepts them |

### Fix Status

`status.status` in `nav_sat_fix`, as the u-blox driver sets it:

| Value | Meaning |
|---|---|
| `-1` | no fix |
| `0` | fix, without a fixed RTK solution |
| `2` | RTK fixed |

## Garmin GPS 18x

| | |
|---|---|
| Connection | USB serial (FTDI), read from `/dev/ttyUSB0` at 9600 baud |
| Driver | `nmea_reader` and `nmea_navsat_driver` |
| Frame | `gps` |
| Settings | the node parameters in `gnss.launch.xml` |

`gpsd` is not used. If it runs on the machine, stop it: only one program can read the port.

## Septentrio

The driver is `septentrio_gnss_driver`, started with its own
`mosaic_x5_rover.launch.xml` and settings.
