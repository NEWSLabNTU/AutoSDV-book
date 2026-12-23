# Environment Setup

A terminal can run AutoSDV only once it knows where three things are installed: ROS 2,
Autoware, and your AutoSDV workspace. Each comes with a setup file, and each is
stacked on the one below.

![The three setup files, and .envrc loading them](../figures/diagrams/env-stack.webp)

| layer | setup file | what it adds |
|---|---|---|
| ROS 2 Humble | `/opt/ros/humble/setup.bash` | the `ros2` command, the client libraries, launch, rosbag |
| Autoware 1.5.0 | `/opt/autoware/1.5.0/setup.bash` | Autoware's packages, installed prebuilt as Debian packages (there is no Autoware source to compile) |
| AutoSDV | `~/AutoSDV/install/setup.bash` | AutoSDV's own packages; created by `just build` |

## Manual Sourcing

The usual ROS 2 habit is to source the setup files yourself, in every new terminal:

```bash
source /opt/autoware/1.5.0/setup.bash    # also sources ROS 2 underneath
source ~/AutoSDV/install/setup.bash      # after `just build`
```

It works, but it is easy to forget in one terminal out of five, and a terminal that
missed a step does not always fail loudly (see [below](#middleware-consistency)).

## direnv

AutoSDV ships a `.envrc` file at the root of the repository.
[direnv](https://direnv.net/) loads it automatically whenever you `cd` into the
folder, and unloads it when you leave. Set it up once:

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

From then on, entering `~/AutoSDV` in any terminal loads the three layers, and also:

- **the middleware**: `RMW_IMPLEMENTATION` is set to CycloneDDS, with the
  repository's [`cyclonedds.xml`]([[ autosdv_src ]]/cyclonedds.xml), which keeps ROS 2 traffic on this computer;
- **the CUDA toolkit** on `PATH`, for the GPU packages.

After the first `just build`, direnv notices the new `install/setup.bash` and
reloads by itself. `just` recipes source the same layers on their own, so they work
from any terminal in the folder.

!!! tip "Without direnv"
    `source .envrc` in the repository root does the same job by hand; it prints a
    warning about the `PATH_add` and `watch_file` lines, which only direnv
    understands. Do it in every terminal.

## Middleware Consistency

ROS 2 programs find each other only if they use the **same middleware**. A terminal
that skipped `.envrc` may fall back to ROS 2's default middleware and then sees
nothing of the running stack: `ros2 topic list` is empty or partial, `ros2 bag record`
writes empty bags, and nothing reports an error. When two terminals disagree, check:

```bash
echo $RMW_IMPLEMENTATION      # rmw_cyclonedds_cpp in every terminal
```

To choose another middleware, choose it for the folder, so every terminal follows:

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
  installing the layers by hand, other middlewares, overlays.
- [ROS 2: Configuring the environment](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Configuring-ROS2-Environment.html)
  and [Using colcon](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html):
  what a setup file and an overlay are in general.
- Next: [Launch Files](launch-files.md), how one command starts the whole stack.
