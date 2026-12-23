# CUDA Point Cloud Pipeline

Point cloud preprocessing can run on the GPU. Three independent arguments select the
backend of each stage:

| Argument | Default | Stage |
|--------|-----|--------------------|
| `pointcloud_backend` | `cpu` | sensing. `cuda` crops the car itself out, deskews, and filters ring outliers |
| `localization_pointcloud_backend` | `cpu` | the NDT input chain: crop box, voxel grid, random downsample |
| `pose_source` | `cuda_ndt` | the scan matcher |

```bash
just launch "vehicle_id:=car_b pointcloud_backend:=cuda localization_pointcloud_backend:=cuda"
```

`pointcloud_backend:=cpu` does no deskewing and no outlier filtering: it only transforms
the cloud to `base_link`.

## Supported LiDARs

`pointcloud_backend:=cuda` works with `robin-w`, `vlp16` and `vlp32c`. With `cube1` the
launch stops with an error, because the Blickfeld driver publishes no per-point time and
its cloud cannot be deskewed.

The Robin-W driver must be built with its default `POINT_TYPE`; see
[Robin-W Driver](sensor-integration/lidar.md#robin-w-driver).

## Single-Container Requirement

Every CUDA stage must load into the same component container, `pointcloud_container`.
`cuda_blackboard` passes an id, not data: the id names a device pointer inside one
process, and a stage in another process finds nothing behind it. This is why each switch
covers a whole stage.

## Data Copies

With both backends on `cuda`, the cloud still crosses between host and GPU three times:

1. to the GPU at the sensing preprocessor's input, since the drivers run on the CPU
2. to the host at the passthrough node that transforms the cloud to `base_link`
3. to the host at the matcher's input: `cuda_ndt_matcher` is a separate process

## Added Filters

Autoware 1.5.0 has no standalone CUDA crop box and no CUDA random downsample. AutoSDV adds
both in the submodule [`src/sensing/cuda_pointcloud_filters`](https://github.com/NEWSLabNTU/cuda_pointcloud_filters/tree/6a5687be711121e040096714861809b2511ec9a7), which skips itself when no
CUDA toolkit is found.

They are submitted upstream as
[autoware_universe#13301](https://github.com/autowarefoundation/autoware_universe/pull/13301),
and the submodule goes away once AutoSDV ships an Autoware release that contains them. Fix
a bug in the upstream branch first, then mirror it here.

## Measurements

| Switch | Result |
|---|---|
| `pose_source:=cuda_ndt` | 1.3-1.6 times as fast as the CPU matcher, 57 % less CPU on Jetson |
| `localization_pointcloud_backend:=cuda` | same pose quality as the CPU chain, at 10 Hz. Speed not measured |
| `pointcloud_backend:=cuda` | not measured on AutoSDV |

The full data flow and the measurements are in [`docs/design/cuda-pipeline-data-flow.md`]([[ autosdv_src ]]/docs/design/cuda-pipeline-data-flow.md) in
the AutoSDV repository.
