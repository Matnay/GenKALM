# GenKALM
A Generalized Kalman Filter Augmented Deep-Learning based Approach for Autonomous Landing in MAVs

![LandingImage](https://github.com/Matnay/GenKALM/blob/master/Pictures/simulation.png)

This code implements our pipeline described in the paper below
Paper: https://ieeexplore.ieee.org/abstract/document/9588758
#### Disclaimer

GenKALM has been tested under ROS Melodic with Ubuntu 18.04. This is research code, any fitness for a particular purpose is disclaimed.

#### Citing

If you use GenKALM in an academic context, please cite the following publication:

    @inproceedings{Mathur2021IRIA,
      author = {Mathur, Pranay and Jangir, Yash and Goveas, Neena},
      title = {A Generalized Kalman Filter Augmented Deep-Learning based Approach for Autonomous Landing in MAVs},
      booktitle = {International Symposium of Asian Control Association on Intelligent Robotics and Industrial Automation },
      year = {2021}
    }
    
    
#### Documentation

Install all dependencies

```
sudo apt install -y \
	ninja-build \
	exiftool \
	python-argparse \
	python-empy \
	python-toml \
	python-numpy \
	python-yaml \
	python-dev \
	python-pip \
	ninja-build \
	protobuf-compiler \
	libeigen3-dev \
	genromfs

pip install \
	pandas \
	jinja2 \
	pyserial \
	cerberus \
	pyulog \
	numpy \
	toml \
	pyquaternion
```

* Create a new workspace:	
```	
mkdir -p ~/catkin_ws/src
```
and run the following commands:
```
cd ~/catkin_ws
catkin init && wstool init src

rosinstall_generator --rosdistro kinetic mavlink | tee /tmp/mavros.rosinstall
rosinstall_generator --upstream mavros | tee -a /tmp/mavros.rosinstall

wstool merge -t src /tmp/mavros.rosinstall
wstool update -t src -j4
rosdep install --from-paths src --ignore-src -y

sudo ./src/mavros/mavros/scripts/install_geographiclib_datasets.sh
sudo apt install ros-kinetic-catkin python-catkin-tools
catkin build

cd ~/catkin_ws/src
git clone https://github.com/PX4/Firmware.git
cd Firmware
git checkout v1.8.0
make posix_sitl_default gazebo
```

* Open a new terminal and type:
```
sudo gedit ~/.bashrc
```
* Add the following lines to the file that opens:
```
source ~/catkin_ws/devel/setup.bash
source ~/catkin_ws/src/Firmware/Tools/setup_gazebo.bash ~/catkin_ws/src/Firmware/ ~/catkin_ws/src/Firmware/build/posix_sitl_default
export ROS_PACKAGE_PATH=ROS_PACKAGE_PATH:~/catkin_ws/src/Firmware
export ROS_PACKAGE_PATH=ROS_PACKAGE_PATH:~/catkin_ws/src/Firmware/Tools/sitl_gazebo
```
* Create a new workspace and copy the codes into the 'src' directory
* For publishing and detecting bounding box coordinates
```
cd <workspace_name>
source devel/setup.bash
python models/detect_ros.py
```
#### Bibliography

This work used the ROS package ([Repository](https://github.com/MikeS96/autonomous_landing_uav)) from the work of [paper](https://arxiv.org/abs/2108.06616), the citation can be seen below :
```
@article{alsuav,
	title        = {Monocular Visual Autonomous Landing System for Quadcopter Drones using Software in the Loop},
	author       = {Saavedra-Ruiz, Miguel and Pinto-Vargas, Ana Maria and Romero-Cano, Victor},
	year         = 2021,
	journal      = {IEEE Aerospace and Electronic Systems Magazine},
	volume       = {},
	number       = {},
	pages        = {1--1},
	doi          = {10.1109/MAES.2021.3115208}
}
```

#### Contact
- Pranay Mathur [![Gmail: Pranay Mathur](https://img.shields.io/badge/gmail-%23D14836.svg?&style=plastic&logo=gmail&logoColor=white)](mailto:matnay17@gmail.com) [![Linkedin: offjangir](https://img.shields.io/badge/-Pranay_Mathur-blue?style=flat-square&logo=Linkedin&logoColor=white&link=https://www.linkedin.com/in/yash-jangir-6a71651a1)](https://www.linkedin.com/in/pranay-mathur1998/)
- Yash Jangir [![Gmail: Yash_Jangir](https://img.shields.io/badge/gmail-%23D14836.svg?&style=plastic&logo=gmail&logoColor=white)](mailto:offjangir@gmail.com) [![Linkedin: offjangir](https://img.shields.io/badge/-Yash_Jangir-blue?style=flat-square&logo=Linkedin&logoColor=white&link=https://www.linkedin.com/in/yash-jangir-6a71651a1)](https://www.linkedin.com/in/yash-jangir-6a71651a1/)


