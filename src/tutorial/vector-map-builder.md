# Vector Map Builder Reference

[Vector Map Builder](https://tools.tier4.jp/vector_map_builder_ll2/) is TIER IV's
browser-based editor for lanelet2 maps. It runs in the browser (no install) and asks
you to sign in with a free TIER IV account. This page shows the operations
[Tutorial 11](11-build-the-map.md) needs to draw a closed loop on a point-cloud map, on the example
corridor map.

## Window Layout

![Vector Map Builder with a point cloud loaded](../figures/labs/lab3/window_overview.webp)

| | |
|---|---|
| menus | **File** imports and exports, **Create** makes a new lanelet map |
| tool tabs | every drawing tool here is on **Lanelet2Maps**, as a switch that stays on while the tool is active |
| view | **2D** (from above; draw in this) or **3D**; rotation on/off |
| **Action** | buttons for the selected object: *Reverse Direction*, *Change Lanelet Width*, *Add Joint Lanelet*, *Measure distance* |
| **Project** | the loaded lanelet map (counts of points, linestrings, lanelets) and the point cloud; eye icons hide or show each |
| **Problem** | problems the editor detects in the map |
| **Edit** | attributes of the selected object, the speed limit among them |
| status bar | x and y under the cursor, in metres; with the Local projector, your map's own coordinates |

![The mouse hints](../figures/labs/lab3/mouse_hints.webp){ width="420" }

Left button selects (in 3D, dragging orbits); right-drag moves the camera; the wheel
zooms; **Shift + left** adds to the selection; **Esc** leaves the active tool.

## Point Cloud Import

1. **File → Import PCD**, **Select PCD files**, pick `pointcloud_map.pcd` from your
   map folder, keep
   *Focus camera to imported file*, **Import**. No metadata file is needed.
2. The cloud appears from above and *Project* lists **1 PointClouds**. Hover over the
   start mark: on your own map it reads close to x = 0, y = 0.

<div class="grid" markdown>

![The File menu](../figures/labs/lab3/file_menu.webp)

![Import PCD](../figures/labs/lab3/import_pcd_dialog.webp)

</div>

A dark cloud: lower the maximum intensity on the *PointCloud* tab. Thin walls: raise
the point budget in *Settings → Basic*.

## Lanelet Map with the Local Projector

1. **Create → Create Lanelet2Maps.**
2. Under *Map Projector Info* the box must read **ProjectorType: Local**; if not,
   *Change Map Projector Info* → *Local*. No latitude or longitude.
3. **Create.**

![Create Lanelet2Maps with the Local projector](../figures/labs/lab3/create_lanelet2maps_local.webp){ width="520" }

!!! warning "The projector must be Local"
    `map_projector_info.yaml` says `projector_type: Local`. A lanelet map made with
    another projector stores latitude and longitude, and Autoware does not place it
    on your point cloud.

## Straight Lanelets

A lanelet has a left and a right boundary (two linestrings) and a direction, start to
end. Draw one straight lanelet along each side of the loop; leave the corners empty.

1. On **Lanelet2Maps**, switch on **Lanelet**.
2. Click where the straight starts, then where it ends, on the car's line, in the
   driving direction. *Project* lists *Lanelets (1)*. **Esc** to leave the tool.
3. **End each straight 1.5-2 m short of the corner** (where the two centrelines would
   cross): the corner lanelet fills the gap, and the gap sets its radius.
4. Repeat for every side, each one clockwise seen from above.

![The first straight drawn along a corridor](../figures/labs/lab3/lanelet_tool_first_lanelet.webp)

The *Edit* panel says **Next Lanelet is not set** until a lanelet follows it. Drag a
point by its arrows to move it.

## Width, Direction and Splitting

**Width.** Select the lanelet, *Change Lanelet Width*, and set the corridor's free width
there less a small margin from each wall; measure with *Measure distance* (below).

**Direction.** The map's gear menu in *Project* → **Lanelet direction** draws arrows
along every lanelet. Fix a wrong one with *Reverse Direction*.

<div class="grid" markdown>

![The gear menu with Lanelet direction](../figures/labs/lab3/lanelet_direction_menu_deck.webp)

![Before Reverse Direction](../figures/labs/lab3/direction_before_deck.webp)

![After Reverse Direction](../figures/labs/lab3/direction_after_deck.webp)

</div>

**Split at the start mark.** Switch on **SplitLanelet** and click the straight through
the start mark **0.5 m behind the origin**, measured with *Measure distance*. The
second half becomes the first's successor; this is the start boundary that lets one
goal drive a whole lap.

## Corners: Add Joint Lanelet

1. Select the straight leading into the corner, then **Shift + click** the one leaving
   it.
2. **Add Joint Lanelet** in *Action*. In a clockwise loop every corner turns
   **right**. Leave *Change Point Interval* at 1.
3. **Add.** A curved lanelet joins the two into one chain.

<div class="grid" markdown>

![Two straights selected and the Add Joint Lanelet dialog](../figures/labs/lab3/add_joint_lanelet_dialog.webp)

![The corner lanelet](../figures/labs/lab3/joint_lanelet_result.webp)

</div>

Close the loop with the corner between the last straight and the first. Then select
each lanelet and check *Edit* no longer says *Next Lanelet is not set*. To redo a
corner, delete it (bin icon in *Edit*), adjust the straights, add it again.

## Speed Limit, Validation and Export

- **Speed limit**: for every lanelet, corners included, enter km/h in *Edit*'s
  **speed limit**, at most 10. A corner may carry less than a straight.
  `just map lanelet-speed` can change the limits after the export.
- **Problem**: the count should be 0 before exporting; each problem names its object.
  `just map check-lanelet`, not this tab, has the final word.
- **File → Export Lanelet2Maps** saves `lanelet2_maps.osm` to the browser's downloads.
  Save it as `lanelet2_map.osm` (note: no `s`) in the map folder. On a shared desktop, a repeat
  download is named `lanelet2_maps (1).osm`; move the newest:

    ```bash
    mv "$(ls -t ~/Downloads/lanelet2_maps*.osm | head -1)" $HOME/maps/corridor/lanelet2_map.osm
    ```

![The speed limit field](../figures/labs/lab3/speed_limit_field_deck.webp){ width="420" }

Do **not** export the projector file: keep the `map_projector_info.yaml` that
`just map downsample` wrote. To edit later, import the point cloud and then your
`lanelet2_map.osm` (*File → Import Lanelet2 map*) instead of drawing again.

## Distance Measurement

*Measure distance* (*Action*): click the two ends; the result appears by the ruler icon
in the bottom bar; click the button again to leave. Use it for lane width, a corner's
gap, clearance from walls, and the distance from the origin to the start boundary.

![A distance readout](../figures/labs/lab3/measure_readout_deck.webp){ width="360" }
