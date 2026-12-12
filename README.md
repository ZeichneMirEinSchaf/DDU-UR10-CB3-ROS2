# DDU-UR10-CB3-ROS2
This repository provides ROS 2 environment for a robot arm (UR10 CB3) with a SCHUNK Gripper (EGH-80-IOL-N), which is equipped via IO-Link using a TURCK Master Module (FEN20-4IOL)

## Deployment

### devcontainer

Open devcontainer in VS Code:
* Open command pallete: `Ctrl+Shift+P`
* Type and select `>Dev Containers: Reopen in Container`

Run dercontainer manually:

```
docker compose up -d
```

### dependencies and build

Resolve ROS 2 dependencies:

```
rosdep update
sudo apt-get update
rosdep install \
    --from-paths "src/schunk_egh80_driver" \
    --ignore-src \
    --rosdistro humble \
    -y
```

Build

```

colcon build \
    --symlink-install \
    --packages-up-to schunk_egh80_driver
```

## Quick start

Ensure that the IO-LINK is available via `192.168.0.252`. Run

```
ros2 run schunk_egh80_driver egh80_driver
```

The lifecycle node is initially unconfigured. To activate it:

```
ros2 lifecycle set /egh80_driver configure
ros2 lifecycle set /egh80_driver activate
```