# Environment Setup

A terminal runs AutoSDV only once it has sourced three setup files, each stacked on
the one below.

![The three setup files, and .envrc loading them](../figures/diagrams/env-stack.webp)

| layer | setup file | what it adds |
|---|---|---|
| ROS 2 Humble | `/opt/ros/humble/setup.bash` | the `ros2` command, the client libraries, launch, rosbag |
| Autoware 1.5.0 | `/opt/autoware/1.5.0/setup.bash` | Autoware's packages, prebuilt Debian packages |
| AutoSDV | `~/AutoSDV/install/setup.bash` | AutoSDV's own packages; created by `just build` |

## Manual Sourcing

The usual ROS 2 habit, in every new terminal:

```bash
source /opt/autoware/1.5.0/setup.bash    # also sources ROS 2 underneath
source ~/AutoSDV/install/setup.bash      # after `just build`
```

It is easy to forget in one terminal out of five, and that terminal does not always
fail loudly (see [below](#middleware-consistency)).

## direnv

[direnv](https://direnv.net/) loads the repository's `.envrc` whenever you `cd` into
the folder, and unloads it when you leave. Set it up once:

1. **Install direnv.**

    ```bash
    sudo apt install direnv
    ```

2. **Hook it into your shell**, following
   [direnv's setup page](https://direnv.net/docs/hook.html). For bash, add this
   line at the end of `~/.bashrc` (zsh: `~/.zshrc` with `zsh`; fish:
   `~/.config/fish/config.fish` with `direnv hook fish | source`):

    ```bash
    eval "$(direnv hook bash)"
    ```

    Open a new terminal so the hook takes effect.

3. **Allow AutoSDV's `.envrc`**, once per clone, and again whenever the file
   changes (direnv asks):

    ```bash
    cd ~/AutoSDV
    direnv allow
    ```

From then on, entering `~/AutoSDV` loads the three layers, and also:

- **the middleware**: `RMW_IMPLEMENTATION` is set to CycloneDDS, with the
  repository's [`cyclonedds.xml`]([[ autosdv_src ]]/cyclonedds.xml), which keeps ROS 2 traffic on this computer;
- **the CUDA toolkit** on `PATH`, for the GPU packages.

direnv reloads by itself after the first `just build`. `just` recipes source the
same layers on their own.

!!! tip "Without direnv"
    Run `source .envrc` in the repository root, in every terminal; ignore its
    warning about `PATH_add` and `watch_file`, which only direnv understands.

## Middleware Consistency

ROS 2 programs find each other only through the **same middleware**. A terminal that
skipped `.envrc` may fall back to the default and silently see nothing of the running
stack: `ros2 topic list` is empty or partial, `ros2 bag record` writes empty bags.
When two terminals disagree, check:

```bash
echo $RMW_IMPLEMENTATION      # rmw_cyclonedds_cpp in every terminal
```

To change middleware, change it for the folder so every terminal follows:

```bash
RMW_IMPLEMENTATION=rmw_zenoh_cpp direnv reload
```

## Missing Layers

| symptom | missing | fix |
|---|---|---|
| `ros2: command not found` | everything | `cd ~/AutoSDV` (direnv), or source the files above |
| `Package 'autosdv_launch' not found` | the workspace | `just build`, then re-enter the folder |
| an error naming an Autoware package | Autoware | check `/opt/autoware/1.5.0` exists: [Recommended Installation](../getting-started/installation/recommended.md) |
| `direnv: error .envrc is blocked` | permission | `direnv allow` |
| works in one terminal, not in another | that terminal's environment | compare `echo $RMW_IMPLEMENTATION`; open it inside `~/AutoSDV` |

## Further Reading

- [Manual Environment Setup](../getting-started/installation/manual-environment.md):
  the layers by hand, other middlewares.
- ROS 2: [Configuring the environment](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Configuring-ROS2-Environment.html)
  and [Using colcon](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html).
- Next: [Launch Files](launch-files.md).
