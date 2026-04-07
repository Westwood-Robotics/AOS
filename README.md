# AOS: AI-Augmented Humanoid Operating System

Current version of AOS: v0.2.4. 

## Updates

* Add ui module
* Add interface module
* Add manipulation module
* Improve control module, e.g., add arm dofs in whole-body control
* Improve locomotion module, e.g., reduce knee bending
* Improve navigation module, e.g., add fine-tuning in the end, add semantic costmap layer
* Improve overall computing efficiency

## Installation

To update from a previous version, make sure to

* download all the files to your local PC
* download the binary controller [here](https://dynabotic.feishu.cn/file/HEZtbxHf6ofB4QxcFksc3Qv9nef) and place the files under `Main PC/THEMIS/THEMIS/Play/Control/`, `Main PC/THEMIS/THEMIS/Play/Locomotion/`, and `Main PC/THEMIS/THEMIS/Play/Manipulation/`, respectively
* update ZED SDK on two jetsons according to [here](https://github.com/WR-Internal/AOS.dev/blob/0.2.4/Body%20Jetson/README.md) if needed
* download PC images [here](https://drive.google.com/drive/folders/1pxmLSPgwKxM0vjknL22y67y0whxW3JSB?usp=sharing) and reinstall if needed

Then connect your PC to THEMIS‘s wifi (e.g., `THEMIS_5G`) and run the following bash command.
```bash
cd Updater
chmod +x update_all.sh
./update_all.sh
```

## ATTENTION

#### 1. THEMIS has three onboard computers. The main computer is used for motion control while the head and body jetsons are for image processing. Please upload the files to the corresponding computers. Within each folder there is a README file for setup instructions before launch. Please follow the instructions correctly.

* Main PC: [README](Main%20PC/)
* Head Jetson: [README](Head%20Jetson/)
* Body Jetson: [README](Body%20Jetson/)

#### 2. Always remember to press the E-STOP immediately in emergencies!

#### 3. For technical details, please refer to [THEMIS Development Reference](https://ni0rjvhhuld.feishu.cn/wiki/XHTTwLzuriVVRNkE5F5cCXOKnRb).


## Licensing

All open-source files contained in this repo for THEMIS is under GNU General Public License (GPL) version 3. Read the full text of [the GNU GPL version 3](https://www.gnu.org/licenses/gpl-3.0.html) for details.  

Contact us for commercial license should you need full rights to create and distribute the platform on your own terms without any open-source license obligations.
