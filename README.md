# AOS: AI-Augmented Humanoid Operating System

Repo of AOS for internal development purposes. Current version of AOS: v0.4.0.

## Updates

- Improve control module, e.g., new whole-body IK
- Improve locomotion module, e.g., new MPC footstep planner
- Improve manipulation module, e.g., Global IK, optimized trajectory control, task termination, etc.
- Improve interaction module, e.g., box carrying and placement
- Improve navigation module, e.g., three navigation modes with better efficiency.
- Improve overall computing efficiency
- New Gamepad UI - a robot-exclusive interface

## Installation

To update from a previous version, make sure to

- download all the files to your local PC
- update ZED SDK on two jetsons according to [here](<https://github.com/WR-Internal/AOS.dev/blob/0.2.4/Body%20Jetson/README.md>) if needed

Then connect your PC to THEMIS‘s wifi (e.g., `THEMIS_5G`) and run the following bash command.

```bash
cd Updater
chmod +x update_all.sh
./update_all.sh
```

## ATTENTION

#### 1. THEMIS has three onboard computers. The main computer is used for motion control while the head and body jetsons are for image processing. Please upload the files to the corresponding computers. Within each folder there is a README file for setup instructions before launch. Please follow the instructions correctly.

- Main PC: [README](<Main%20PC/>)
- Head Jetson: [README](<Head%20Jetson/>)
- Body Jetson: [README](<Body%20Jetson/>)

#### 2. Always remember to press the E-STOP immediately in emergencies!

#### 3. For technical details, please refer to [THEMIS Development Reference](https://ni0rjvhhuld.feishu.cn/wiki/XHTTwLzuriVVRNkE5F5cCXOKnRb).

## Licensing

All open-source files contained in this repo for THEMIS is under GNU General Public License (GPL) version 3. Read the full text of [the GNU GPL version 3](https://www.gnu.org/licenses/gpl-3.0.html) for details.

Contact us for commercial license should you need full rights to create and distribute the platform on your own terms without any open-source license obligations.
