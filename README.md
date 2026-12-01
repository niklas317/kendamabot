# Kendamabot

ROS 2 Jazzy workspace for developing and testing the AgileX Piper arm. The step-response panel can connect to a MuJoCo simulation or to a real arm over SocketCAN.

## Start in the dev container

On Linux with Docker and the VS Code Dev Containers extension, open this folder and select **Dev Containers: Reopen in Container**. The image installs the ROS and Python dependencies. Build the mounted workspace from a container terminal:

```bash
colcon build --symlink-install
```

The checkout is mounted at `/ros2_ws`, so source edits and build outputs are visible on the host. The image installs ROS dependencies from the package manifests with `rosdep` and Python dependencies from [requirements.txt](requirements.txt).

## Run the panel

Run the simulation panel from the container terminal:

```bash
./launch_step_panel.sh
```

RViz needs a local X11 display (XWayland also works). If the X server denies access, run `xhost +SI:localuser:"$(id -un)"` on the host and retry. The container forwards `DISPLAY` and uses Mesa software rendering.

For a headless launch of the server and robot model, run:

```bash
./launch_step_panel.sh rviz:=false
```

Use `./launch_step_panel.sh --show-args` for the full list of launch options. Set `sim_viewer:=true` to open the MuJoCo viewer alongside RViz, or `config:=/path/to/tests.yaml` to load a custom test matrix. The [default test matrix](src/piper/config/step_tests.yaml) is a starting point for custom runs.

To inspect the robot model and joint limits in RViz without starting the step-response stack, source the workspace and run:

```bash
source install/setup.bash
ros2 launch piper_description display_xacro.launch.py
```

Step-response recordings and backend logs go under `~/piper_step_data/` inside the container. Copy runs you want to keep into the mounted workspace or onto the host before recreating the container.

## Develop and test

After source changes, run `colcon build --symlink-install` in a fresh container terminal. Rebuild the dev container after changing package dependencies or the Dockerfile.

The container defines two Bash aliases. Run them from the workspace root.

| Alias | What it does |
| --- | --- |
| `src` | Sources `install/setup.bash` to load the built workspace into the current shell. |
| `remove` | Deletes the `build/`, `install/`, and `log/` directories for a clean rebuild. |

Run the step-response unit tests from the workspace root:

```bash
source install/setup.bash
python3 -m pytest src/piper/test/test_step_tools.py
```

## Connect the real arm

Bring up the SocketCAN interface on the Linux host before selecting **Real robot**. The container uses host networking, so it can access the host's CAN interface. The launcher defaults to `can0`. Pass `can_port:=<interface>` if your setup uses another name. See the [step-response procedure](docs/step_response_procedure.md) for hardware bring-up, panel controls, recording, and analysis.

The upstream CAN helpers live in [legacy/](legacy/). Run them on the Linux host.

| Script | Purpose |
| --- | --- |
| `can_activate.sh` | Configures and brings up one CAN adapter. |
| `find_all_can_port.sh` | Lists CAN interfaces and their USB bus IDs. |
| `can_config.sh` | Configures one adapter or uses a USB-port mapping for multiple adapters. |
| `can_muti_activate.sh` | Configures multiple adapters from mappings defined in the script. |

## Workspace

| Package | Purpose |
| --- | --- |
| `piper` | SocketCAN driver, step-response server, test runner, and analysis |
| `piper_msgs` | Driver messages and services |
| `piper_description` | Robot models, meshes, and visualization launches |
| `piper_mujoco` | Simulated arm backend |
| `piper_rviz_plugins` | RViz panel for step tests and goal poses |

## Licenses & contributors

Kendamabot's original work is licensed under [Apache-2.0](LICENSE). The [licenses/](licenses/) folder preserves the original license texts and contains the [third-party notices](licenses/THIRD_PARTY_NOTICES.md). Each ROS package has its own `LICENSE` file with attribution.

- **Niklas Peter** — workspace migration and dev container setup.
- **Malte Loos** — ROS 2 Jazzy port, step-response and goal-pose tooling, launcher, and procedure.
