# Main PC Documentation

## Dependencies

#### Python 3.6+ (pip, numpy, pyserial, termcolor, numba, posix_ipc, lcm)

### Allow Executing Bash/Binary File As Program

1. Download the binary controller [here](https://dynabotic.feishu.cn/file/HEZtbxHf6ofB4QxcFksc3Qv9nef) and place the files under `THEMIS/THEMIS/Play/Control/`, `THEMIS/THEMIS/Play/Locomotion/`, and `THEMIS/THEMIS/Play/Manipulation/`, respectively.
2. Go to THEMIS folder.
   ```bash
   cd THEMIS/THEMIS
   ```
3. Run the following commands.
   ```bash
   chmod +x Play/bootup.sh
   chmod +x Play/bootup_gamepad.sh
   chmod +x Play/sim_bootup.sh
   chmod +x Play/terminate.sh
   chmod +x Play/terminate_chair.sh
   chmod +x Play/Control/control_manager
   chmod +x Play/Locomotion/locomotion_manager
   chmod +x Play/Manipulation/manipulation_manager
   chmod +x Play/Manipulation/startup_setup.sh
   chmod +x Play/Navigation/startup_setup.sh
   chmod +x Play/UI/startup_setup.sh
   chmod +x Simulation/launch_gazebo.sh
   chmod +x Startup/run_ui
   chmod +x Startup/startup_setup.sh
   chmod +x Startup/usb_latency_setup.sh
   chmod +x Util/poweroff.sh
   ```

### Startup Setup Before Launch

1. Go to THEMIS folder.
   ```bash
   cd THEMIS/THEMIS
   ```
2. Config launch setup in `Play/config.py`.
3. Run the bash file.
   ```bash
   Startup/startup_setup.sh
   ```

### Operating

1. Go to THEMIS folder.
   ```bash
   cd THEMIS/THEMIS
   ```
2. Run the bash file and follow the guidance.
   ```bash
   Play/bootup.sh
   ```
3. Terminate in the end.
   ```bash
   Play/terminate.sh
   ```

### Simulation (THEMIS Gym)

THEMIS Gym simulation is based on a custom library to interact with Gazebo. Please refer to [README](THEMIS/THEMIS/Simulation) in the Simulation folder for detailed instructions.

### Navigation Stack

The Navigation stack implementation is in Navigation folder, please refer to [README](THEMIS/THEMIS/Play/Navigation) for more information.

### Gamepad UI

#### About
The Gamepad UI provides real-time monitoring of the robot’s system status, including thread performance, battery status, BEAR states, live video streaming, and 2D/3D visualizations of THEMIS and its surrounding environment.
With this interface, you have full control over the robot and access to all the information needed to make the most of its capabilities.

#### User Manusal
A detailed introduction to the user interface can be found [here](https://ni0rjvhhuld.feishu.cn/wiki/CWtFw3NHkinTWhkqPVBcmGMQnJe).

#### How to Launch
The UI binary file is located at `THEMIS/THEMIS/Startup/run_ui`. You can launch the app by running the following command:
```bash
./run_ui --port=5000
```
