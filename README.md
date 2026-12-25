# GenKALM

A Generalized Kalman Filter Augmented Deep-Learning based Approach for Autonomous Landing in MAVs

![LandingImage](Pictures/simulation.png)

#### Pipeline

![Pipeline](Pictures/FlowChart.png)

| Node | Role |
| --- | --- |
| `detector_node.py` | Applies CLAHE, detects the pad with YOLO, converts the box to a state and Kalman-filters it. Publishes `/predicted_states`, and an annotated `/detector/image` |
| `landing_controller` | Climbs to the search height, centres over the pad with PID control, descends while aligned and hands over to `AUTO.LAND` |
| `collect_images.py` | Saves enhanced camera frames for labelling |
| `train.py` | Trains the detector |
| `keyboard_teleop.py` | Flies the vehicle manually, e.g. to collect images |

#### Installation

Requires Ubuntu 20.04 with ROS Noetic, and [PX4](https://docs.px4.io) for simulation.

```
sudo apt install ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-cv-bridge python3-catkin-tools python3-pygame
sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh
pip3 install ultralytics

mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/Matnay/GenKALM.git
cd .. && catkin build
source devel/setup.bash
```

#### Training the detector

Trained weights are not included.

1. Start the simulation or vehicle with MAVROS and a downward-facing camera, fly over the pad and save images:
   ```
   rosrun landing_detection keyboard_teleop.py
   rosrun landing_detection collect_images.py image:=<camera topic> _output:=$HOME/landing_pad/images/train
   ```
2. Label them in the YOLO OBB format and split them as described in `config/landing_pad.yaml`.
3. Train. The weights are saved to `runs/obb/train/weights/best.pt`:
   ```
   cd ~/catkin_ws/src/GenKALM
   python3 scripts/train.py --data config/landing_pad.yaml
   ```

Axis-aligned YOLO models also work, but the vehicle then does not align its yaw with the pad.

#### Landing

With MAVROS running:

```
roslaunch landing_detection landing.launch model:=/path/to/best.pt image_topic:=<camera topic>
```

The vehicle starts the landing when the pilot arms it and switches to `OFFBOARD`; leaving `OFFBOARD` returns control to the pilot.
In simulation, add `auto_arm:=true` to do this automatically.

The camera image must point up towards the front of the vehicle. Heights are relative to the take-off point, so the pad
should be at about the same level. Gains, heights and tolerances are in `config/landing.yaml`; test them in simulation before flying.

#### Citing
This code implements the pipeline described in our [paper](https://ieeexplore.ieee.org/abstract/document/9588758).

If you use GenKALM in an academic context, please cite the following publication:

```bibtex
@inproceedings{Mathur2021IRIA,
  author    = {Mathur, Pranay and Jangir, Yash and Goveas, Neena},
  title     = {A Generalized {Kalman} Filter Augmented Deep-Learning based Approach for Autonomous Landing in {MAVs}},
  booktitle = {2021 International Symposium of Asian Control Association on Intelligent Robotics and Industrial Automation (IRIA)},
  year      = {2021},
  pages     = {1--6},
  publisher = {IEEE},
  doi       = {10.1109/IRIA53009.2021.9588758}
}
```


The PID and landing controllers are derived from the ROS package ([Repository](https://github.com/MikeS96/autonomous_landing_uav)) from the work of [paper](https://arxiv.org/abs/2108.06616)


#### Contact
- Pranay Mathur [![Gmail: Pranay Mathur](https://img.shields.io/badge/gmail-%23D14836.svg?&style=plastic&logo=gmail&logoColor=white)](mailto:matnay17@gmail.com) [![Linkedin: offjangir](https://img.shields.io/badge/-Pranay_Mathur-blue?style=flat-square&logo=Linkedin&logoColor=white&link=https://www.linkedin.com/in/yash-jangir-6a71651a1)](https://www.linkedin.com/in/pranay-mathur1998/)
- Yash Jangir [![Gmail: Yash_Jangir](https://img.shields.io/badge/gmail-%23D14836.svg?&style=plastic&logo=gmail&logoColor=white)](mailto:offjangir@gmail.com) [![Linkedin: offjangir](https://img.shields.io/badge/-Yash_Jangir-blue?style=flat-square&logo=Linkedin&logoColor=white&link=https://www.linkedin.com/in/yash-jangir-6a71651a1)](https://www.linkedin.com/in/yash-jangir-6a71651a1/)