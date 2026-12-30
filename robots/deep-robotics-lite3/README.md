# Deep Robotics Lite3

![Lite3](assets/robot.jpg)

The default deployment targets a Jetson Orin Nano with ROS 2 Humble, Zenoh, a MID-360, an Orbbec Gemini 330 series camera and a Lite3 motion host. The separate simulation deployment targets Linux x86-64 with MuJoCo.

## Hardware

From the Robonix checkout initialize the interface submodules and set up the CLI. Use a shell with the Jetson ROS dependencies and the Robonix Python API.

```bash
git submodule update --init -- capabilities/lib
rbnx setup "$PWD"
cd robots/deep-robotics-lite3
cp -n .env.example .env
./build.sh --mode hardware
```

Set the VLM variables in the ignored .env file before boot. Check the host and sensor addresses in robonix_manifest.yaml, UDP feedback port 43897, motion host port 43893, ROS domain, sensor profiles and the fixed transforms in urdf/Lite3.orbbec.urdf. Set SCENE_NATIVE_PYTHON in the environment if a separate Scene interpreter is required. Keep the audio bridge on a trusted network. The only external package checkouts are [pcld2lscan](https://github.com/syswonder/service-pcld2lscan-rbnx) and [find_object](https://github.com/syswonder/skill-find-object-rbnx), both on main.

The hardware localization profile expects a saved slam_test map under maps/ in this directory. Point that directory at your existing map store or set MAPPING_MAPS_DIR in the manifest. Keep SCENE_MAP_ID and mapping.config.map_id in sync. For a new site select mapping mode first. Allow automatic initial localization on reload. Check the position and heading on site if multiple candidates are returned.

The hardware launcher defaults to `$HOME/.robonix/scene/objects.db` for Scene object memory. Set `SCENE_OBJECT_MEMORY_DB` in `.env` to a separate writable file if a previous Milvus installation used a directory at that path. A new file starts with empty object memory and leaves the old data unchanged.

Boot activates hardware and exposes navigation. Review the [chassis limitations](../../primitives/chassis/deep_robotics_lite3/README.md) and verify an independent stop mechanism before running ./start.sh --mode hardware. Use ./stop.sh --mode hardware to shut down. Never run both modes together.

Soma loads soma.orbbec.yaml. The shared robot_description package is the only hardware model publisher. The calibrated hardware and simulation URDFs share the four BSD-3-Clause meshes from [DeepRoboticsLab via the Lite3 description package](https://github.com/syswonder/primitive-deep_robotics-lite3_description/tree/66e852d777698475e31db72d5db56c0cedbc20dc/deep_robotics_model/Lite3/Lite3_urdf). See [the model license](urdf/LICENSE.txt). No legacy publisher is needed.

## Simulation

Use Docker Compose v2, a readable /dev/dri/renderD128, Node.js 20+, npm and the Robonix ROS base images. Set LITE3_VENDOR_DIR to a dedicated checkout of [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy) at 1c4a8f14c9c531903fa5a26783e3f9b99d1039d9 and initialize the model submodule with `git submodule update --init third_party/deep_robotics_model`. At that revision a bare `git submodule update --init` stops with `No url found for submodule path 'third_party/Lite3_MotionSDK/URDF' in .gitmodules` and leaves the model directory empty. The reference [model](https://github.com/DeepRoboticsLab/deep_robotics_model) revision is b452a1f404d37155400242f18e454fed8bcc51b8. The build patches these external checkouts.

The simulation build prepares its assets automatically. Lite3 uses the House 187 scene from Robonix Hub. The scene metadata and immutable Hub record are kept in `deploy/simulation/assets/` and `deploy/simulation/assets.lock.json`. The build verifies the archive SHA-256 and shares the archive cache at `$ROBONIX_ASSETS_CACHE` (default `~/.cache/robonix/assets`).

Lite3 carries its own Web3D source and npm lockfile under `deploy/simulation/web3d/`. The browser mirrors the native simulator through `/api/state`. The build applies [local patches](deploy/simulation/patches) to the controller and model checkouts, adapts the patched MJCF for House 187 and copies the four [Lite3 meshes](urdf/meshes) into the viewer. Run `deploy/simulation/fetch-assets.sh` to prefetch the scene before building.

Set `VLM_BASE_URL`, `VLM_API_KEY` and `VLM_MODEL` in `.env` before starting the simulator. Simulation starts in mapping mode with no saved map required. To reuse a map, save it in the Mapping panel, then set `map_mode: localization` and `map_id` to the saved ID in `deploy/simulation/robonix_manifest.yaml` before restarting.

```bash
./build.sh --mode simulation
./start.sh --mode simulation --viewer web
./stop.sh --mode simulation
```

Simulation uses deploy/simulation/robonix_manifest.yaml, domain 42 and Fast DDS. The bridge provides synthetic camera and lidar streams. The chassis backend uses ROS topics in the container and requires no motion host address.

## Robonix Client

Run `robonix-client --robot-host 127.0.0.1` on the deployment host after boot. Both modes bind [Client Gateway](../../services/client_gateway/README.md) to `127.0.0.1:7870`. Rebuild the simulation image with `./build.sh --mode simulation` to install the Gateway dependencies.

Simulation enables limited velocity and step commands for `lite3_quadruped`. Hardware leaves Gateway motion controls locked. Set `controllers` and `move_limits` in the hardware manifest only after verifying safe limits and an independent stop.
