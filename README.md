# ros_ora26

The ORA software for 2026.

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

For more detailed guidelines, please see [Git Workflow & Contributing Guidelines](https://docs.ourobotics.org/software/contributing/git-workflow) posted on the [OU Robotics documentation site](https://docs.ourobotics.org/).

- Create a new branch off of `main` that follows an imperative naming scheme (e.g., `fix-odom-tf-leak`)
- Write code that is follows the topic of the created branch
  - Branches should be focused on a single topic
  - This can be done in your IDE of choice, such as VS Code
- Commit code using clear, imperative commit messages (e.g., `Add missing transform link between map and odom.`)
- Push the code upstream to your branch
- Open a pull request (PR) and have it reviewed by _at least_ one other member
- Merge your code!
