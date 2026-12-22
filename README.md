# ros_ora26

The ORA software for 2026.

## Controller Reference

Quick reference for the Xbox One controller button mappings. Button numbers follow the ROS 2 joystick interface.

### Button Mapping

- **D-Pad Up** 
   Enables 'Velocity Mode', allowing the drive forward toggle to be engaged.
 **DPad Down** 
  - Enables 'GPS Mode', allowing Autonomous Mode to be engaged.
- **A**
  - Reset Navigation.
- **B** 
  - Enables the software emergency stop (not implemented yet).
- **X**
  - (GPS Mode Activated)
    - Enable/Disable 'Autonomous Mode', having the robot navigate to the currently selected GPS point.
  - (Velocity Mode Activated)
    - Enable/Disable 'Drive Forward Mode', having the robot continuously move forward.
- **Y** 
  - Set course. Cycles between different courses stored in our GPS waypoints.
- **Left Bumper** 
  - Normal deadman switch. Must be held down while moving the left joystick.
- **Right Bumper** 
  - Turbo Mode deadman switch. Must be held down while moving the left joystick.
- **Share Button** 
  - Reload GPS waypoints if any changes were made to the `~/ora_navigation/config/waypoints.yaml`.

### Feedback Patterns

- **`k_north_course_feedback_`**
  - **Pattern:** 1 long pulse
  - **Trigger:** Course selection set to North Course (Course 1).

- **`k_south_course_feedback_`**
  - **Pattern:** 2 long pulses
  - **Trigger:** Course selection set to South Course (Course 2).

- **`k_toggle_enabled_feedback_`**
  - **Pattern:** 1 short pulse
  - **Trigger:** Feature enabled (e.g., Enable Auton, Enable Drive Forward).

- **`k_toggle_disabled_feedback_`**
  - **Pattern:** 2 short pulses
  - **Trigger:** Feature disabled (e.g., Disable Auton, Disable Drive Forward).

- **`k_update_feedback_`**
  - **Pattern:** 1 long pulse, 1 short pulse
  - **Trigger:** Reload operation complete (e.g., Reload Waypoints).

- **`k_high_impact_feedback_`**
  - **Pattern:** Sustained long pulse
  - **Trigger:** System reset or safety action (e.g., Reset Navigation, E-Stop Activation).
  
## Service Callbacks

- **`setCourseClientCallback`**
  Cycles between North and South courses. Triggers `k_north_course_feedback_` when set to True (North Course) and `k_south_course_feedback_` when set to False (South Course).

- **`setAutonClientFeedback`**
  Triggers `k_toggle_enabled_feedback_` when autonomous mode is enabled and `k_toggle_disabled_feedback_` when disabled.

- **`reloadWaypointClientFeedback`**
  Triggers `k_update_feedback_` upon successful completion of waypoint reload.

- **`resetNavigationClientFeedback`**
  Triggers `k_high_impact_feedback_` upon successful completion of navigation reset.


## Environment setup

### Install ROS 2 Jazzy

Install instructions can be found [here](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Make sure to select the full desktop install (`ros-jazzy-desktop`) to ensure that we have access to GUI tools, such as RViz. Also install the dev tools (`ros-dev-tools`) so we can use `rosdep` and `colcon`. After installation, you can run this command to automatically source your ROS 2 install with every new terminal session (if you are using Bash).

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

### Clone the repo
```bash
mkdir ~/ros2_ws && cd ~/ros2_ws
git clone --recurse-submodules https://github.com/oaklandrobotics/ros_ora26 src
```

> [!TIP]
> If you previously cloned the repo without the  `--recurse-submodules` flag, you can clone the submodules later by running this from the `src` directory:
> ```bash
> git submodule update --init --recursive
> ```

### Install ROS 2 dependencies

`rosdep` is a utility for installing and satisfying dependencies for ROS 2 packages. Read more about it [here](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html). 

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

> [!NOTE]
> If it throws an error about not being initialized, run these commands:
> ```bash
> sudo rosdep init
> rosdep update
> ```

### Build and source the workspace

`colcon` is a utility for compiling and building the workspace. 

```bash
# Build the workspace
colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release
# Source the workspace
. install/setup.bash
```

### Run (or launch) something!

You should now be able to run nodes with `ros2 run` or start launch files with `ros2 launch`.
For example, you can bring up the robot with the main launch file:

```bash
ros2 launch ora_launch robot.launch.py
```

## How to contribute

TODO

### Fork the repo (or make a branch)

### Write some code!
This can be done in your IDE of choice, such as VS Code.

### Commit and push the code

### Open a pull request and have it reviewed

### Merge it