# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

UWB tracking system for Unitree Go2 robot. The robot automatically follows a UWB tag using the Unitree SDK2.

## Build Commands

```bash
cd /home/unitree/sdk2_tracking
mkdir -p build && cd build
cmake ..
make
```

## Run Commands

```bash
# Tracker with auto-start (recommended)
./run_tracker.sh

# Or directly with auto mode:
./build/uwb_tracker enP8p1s0 --auto

# App-controlled mode (waits for enable from Unitree Go App):
./build/uwb_tracker enP8p1s0

# Debug tool - view UWB data without robot movement
./build/uwb_subscriber enP8p1s0
```

## Architecture

The system has two executables:

- **uwb_tracker.cpp** - Main tracking controller that reads UWB data and sends velocity commands via ObstaclesAvoidClient (with SportClient for setup)
- **uwb_subscriber.cpp** - Debug tool to view raw UWB data without controlling the robot

Both use DDS (CycloneDDS) for communication via the `rt/uwbstate` topic.

### Control Modes

1. **Auto mode** (`--auto` flag): Starts tracking immediately when UWB data is received
2. **App mode** (no flag): Waits for `enabled_from_app` flag to be set via Unitree Go App

### Control Loop

- Runs at **50Hz** (20ms interval)
- Prints debug info: tag position, distance error, angle, and velocity commands

## Key Dependencies

- unitree_sdk2 - Robot control SDK
- ddsc/ddscxx - DDS communication
- iceoryx v2.0.2 - Shared memory transport

## Tracking Algorithm

Located in `src/uwb_tracker.cpp`:

1. Read UWB spherical coordinates (azimuth, elevation, distance)
2. Convert to cartesian (x=forward, y=left, z=up)
3. P-controller generates velocity commands:
   - vx = kp_dist × (distance - target)
   - vy = 0.1 × y (lateral centering)
   - vyaw = kp_angle × atan2(y, x)

## Configuration Parameters

Edit in `src/uwb_tracker.cpp` InitConfig() function:

| Parameter | Default | Description |
|-----------|---------|-------------|
| target_distance | 1.0m | Desired distance to tag |
| distance_tolerance | 0.2m | Acceptable error margin |
| max_linear_speed | 0.3 m/s | Max forward/backward speed |
| max_angular_speed | 0.5 rad/s | Max rotation speed |
| linear_kp | 0.3 | Distance proportional gain |
| angular_kp | 0.8 | Angle proportional gain |
| lateral_kp | 0.1 | Lateral centering gain |
| data_timeout_ms | 500ms | Safety timeout |

## Startup Sequence

1. Initialize ChannelFactory with network interface
2. Create SportClient and call `RecoveryStand()` for stable pose
3. Create ObstaclesAvoidClient and enable with `SwitchSet(true)`
4. Call `UseRemoteCommandFromApi(true)` to allow Move commands
5. Enter control loop waiting for UWB data

## Safety Features

- Data timeout: Stops robot if no UWB data for 500ms
- Speed clamping: All commands limited to max values
- Balance stand: Robot initialized to stable pose via RecoveryStand()
- Obstacle avoidance: Uses official ObstaclesAvoidClient with Lidar for automatic obstacle detection
- App control: Can enable/disable tracking remotely via Unitree Go App

## Obstacle Avoidance

The tracker uses the official Unitree SDK2 `ObstaclesAvoidClient` for obstacle detection:

- **Client**: `unitree::robot::go2::ObstaclesAvoidClient`
- **Enable**: `obstacle_client.SwitchSet(true)`
- **Move**: `obstacle_client.Move(vx, vy, vyaw)` - velocity commands with automatic obstacle avoidance

Key functions from `/usr/local/include/unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp`:

| Function | Description |
|----------|-------------|
| `SwitchSet(bool)` | Enable/disable obstacle avoidance |
| `Move(x, y, yaw)` | Move with velocity and obstacle avoidance |
| `MoveToAbsolutePosition(x, y, yaw)` | Navigate to absolute position |
| `MoveToIncrementPosition(x, y, yaw)` | Navigate to relative position |

## UWB Data Structure

The `uwbstate` topic provides:
- Tag position (spherical: azimuth, elevation, distance)
- Tag IMU data (quaternion, accelerometer, gyroscope)
- Robot IMU data
- Joystick data
- `enabled_from_app` flag for app-controlled mode

## Network Interface

Default interface is `enP8p1s0` (Ethernet to robot at 192.168.123.x).

Alternative interfaces may include `eno1` depending on system configuration.

## Rebuild After Changes

```bash
cd /home/unitree/sdk2_tracking/build && make
```

## Files

```
sdk2_tracking/
├── CLAUDE.md           # This file
├── README.md           # Project overview (Dutch)
├── CMakeLists.txt      # Build configuration
├── run_tracker.sh      # Startup script
└── src/
    ├── uwb_tracker.cpp     # Main tracking controller
    └── uwb_subscriber.cpp  # Debug UWB viewer
```
