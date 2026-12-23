# Docker Setup (unmaintained)

!!! danger "This image does not build. Do not start here."

    **If you want a container, use the
    [Desktop Container](../../running/container.md)**, a different image that is
    published for both architectures and runs the simulations on any laptop. To
    install on the host, see [Software Installation](./overview.md).

    The Jetson Dockerfile in [`docker/jetson/`]([[ autosdv_src ]]/docker/jetson) fails for two reasons:

    1. Its final step runs `./scripts/setup-dev-env/setup-dev-env.sh -y`, a
       script that no longer exists.
    2. Its base image, `nvcr.io/nvidia/l4t-tensorrt:r8.6.2-devel`, is from
       JetPack 5; Autoware 1.5.0 for arm64 targets JetPack 6.2.2 or newer
       (L4T 36.5).

The image built an L4T environment from the exact commit of your local checkout.
Its files remain under `docker/`: the `Dockerfile`, a `Makefile` (`build`, `run`,
`run-rocker`, `save`), `nvidia-l4t-apt-source.list`, and the original
[`README.md`]([[ autosdv_src ]]/README.md).

## Revival Steps

1. Choose an L4T 36.5 base image with a matching TensorRT.
2. Replace the deleted script with `./setup.sh --run --profile dev --yes`.
3. Decide whether to bake in the 2-3 GB Autoware Debian download (a very large
   image) or fetch it at run time (no offline use).
4. Build TensorRT engines on the target board after the container starts: they
   are tied to the TensorRT version **and** the GPU, so no image can be fully
   self-contained.
