# fabrics-demo

A Franka Panda in MuJoCo picks up a red object, avoids a moving blue ball, and places the object at the yellow cross. Perception, camera scheduling, planning, control, and evaluation run in C++.
![Full MuJoCo run showing the Panda avoiding the moving ball, grasping the red object, placing it at the yellow cross, and retreating](media/demo.gif)

## Build and run

The demo has been verified on Ubuntu 26.04 with ROS 2 Lyrical. Run the commands below from the repository root.

### Native Ubuntu (X11)

```bash
bash scripts/demo.sh
```

To launch an existing build, run `bash scripts/demo.sh --run-only`.

### WSL2 (WSLg)

Set `GALLIUM_DRIVER=d3d12` to enable GPU acceleration for the MuJoCo window and offscreen RGB-D rendering. On a clean WSL2 installation, Mesa can otherwise select `llvmpipe` and render on the CPU, which can cause the demo to time out.

```bash
GALLIUM_DRIVER=d3d12 bash scripts/demo.sh
```

To launch an existing build, run `GALLIUM_DRIVER=d3d12 bash scripts/demo.sh --run-only`.

### Build options

On the first run, the script configures the ROS 2 package source, installs missing system dependencies, builds CasADi and the ROS 2 workspace, and opens the MuJoCo window. Installing system dependencies requires network access and sudo.

To prepare or build the workspace separately:

```bash
bash scripts/setup.sh deps
bash scripts/setup.sh casadi
bash scripts/setup.sh build
```

Set `CASADI_PREFIX=/path/to/casadi` during build and launch to reuse an existing CasADi 3.8.0 installation. The workspace build uses `ros2_ws/build`, `ros2_ws/install`, and `ros2_ws/log`. The default local CasADi installation lives under `.local/`.

Each demo run writes `runtime.log`, `episode.json`, `episode.jsonl`, and `result.json` to a new directory under `runs/`. The runner closes the window and cleans up its child processes when it exits.

The launcher starts a local Zenoh router and uses ROS domain 43 by default. Set `USE_EXISTING_ZENOH_ROUTER=1` to reuse a running router. Offscreen RGB-D rendering uses EGL by default in windowed mode. Set `FABRICS_CAMERA_EGL=0` to use GLFW for the cameras, or `HEADLESS=true` to run without a window.

## Reference

Max Spahn, Martijn Wisse, and Javier Alonso-Mora. *Dynamic Optimization Fabrics for Motion Generation*. IEEE Transactions on Robotics, 39(4), 2684–2699, 2023. [Paper](https://doi.org/10.1109/TRO.2023.3255587)
