# Towards Dextrous Robotic Manipulation in Virtual Reality

Welcome to the repository of my Masters Project.
This project was done at the University of Groningen at the Agile Sensing and Inteligence Group (ASIG).
Furthermore, this project was supervised by Dr. Kailai Li and Qihao Yuan, both members of ASIG.

During my project, I experimented with finger motion capture gloves, the Manus Quantum Metagloves, and I used it to control a virtual robotic hand in a MuJoCo simulation.
I also attached a camera to the glove, which allowed for a 3D pose estimation using VINS-Mono and a simulated hand at that pose.

The project uses code from two previous repositories. 
First we used [the ROS2 Manus glove driver](https://github.com/ASIG-X/manusGlove) from Qihao Yuan.
This publishes the data from the glove as ROS2 messages and included a MuJoCo simulation of a static hand with moving fingers, controlled by the glove.
We also used [a VINS-MONO-ROS2 implementation](https://github.com/dongbo19/VINS-MONO-ROS2).
This follows the method of Qin et al. and publishes the relevant data as ROS2 messages.

Next to these two code bases, we added a calibration part, which is executed before VINS-Mono starts.
For this part we printed ArUco markers, one large marker (5 cm) with ID 0 and 8 smaller markers (1 cm) with IDs 1 through 8.
The large ID 0 marker denotes the world frame, and every camera pose received by the MuJoCo client script is transformed using the detection of this marker at timestep zero.
The smaller markers are attached to the fingertips and are used to determine the relative pose between the camera and the base of the glove.

![Glove with markers](images/Glove_WorldFrame.jpg)

*The glove with ArUco markers on its fingertips and the world frame marker.*

![Virtual hand](images/virtual_hand.png)

*The virtual hand with a model of the camera in MuJoCo.*

![Handing over an object between two hands](images/Handing_over_pillar.png)

*An experiment with two hands: Passing an object from on hand to the other.*

## Prerequisites and installation

The VINS-Mono repository gives the following prerequisites for libraries.
* OpenCV 4.2.0
* [Ceres Solver](http://ceres-solver.org/installation.html) 1.14.0
* Eigen 3.3.7

The source code for the ceres solver is included and should be built from source.

```bash
cmake .. -D MINIGLOG=ON -D GFLAGS=OFF -D BUILD_TESTING=OFF
```

OpenCV should also be built from source.
The files can be cloned as follows.
```bash
cd ~
git clone --branch 4.2.0 --depth 1 https://github.com/opencv/opencv.git
git clone --branch 4.2.0 --depth 1 https://github.com/opencv/opencv_contrib.git
```
After that it can be built using 
```bash
cd opencv
mkdir build && cd build

cmake -D CMAKE_BUILD_TYPE=RELEASE -D CMAKE_INSTALL_PREFIX=/usr/local -D OPENCV_EXTRA_MODULES_PATH=~/opencv_contrib/modules -D OPENCV_GENERATE_PKGCONFIG=ON -D BUILD_EXAMPLES=OFF -D CMAKE_CXX_STANDARD=14 -D BUILD_TESTS=OFF -D BUILD_PERF_TESTS=OFF ..

make -j$(nproc)
sudo make install
sudo ldconfig
```
Before building VINS-Mono
```bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib
```

Installing these allows you to build and run the VINS-Mono nodes.

In order to be able to run the manus driver, you need to do the following. These instructions are adapted from the [original repository](https://github.com/ASIG-X/manusGlove).
1. Install Manus Core on a Windows machine and upload your license to the dongle. A "Feature" license is required, otherwise you won't get message from Manus SDK.
2. Follow [this guide](https://docs.manus-meta.com/2.4.0/Plugins/SDK/Linux/#installation) to install dependencies for Manus SDK. You should follow instructions for the "core Integrated" mode.
3. Build packages with `colcon build` and source the environment `source ~/ros2_ws/install/setup.bash`. Then run `ros2 run manus_ros2 rawdata_publisher`. Now you should see topics like `/manus_node_poses_0` and `manus_node_hierarchy_0`. There should be a pair of such topics for each glove.

We placed the VINS-Mono repository in the `src` folder as well, as you can see.

## How to run

To run the whole setup for two gloves, you can execute the following commands in your terminal.

### Camera
The cameras we attached are realsense D435i cameras. The cameras can be started using [the ROS wrapper for realsense cameras](https://github.com/realsenseai/realsense-ros).

To be specific, I used the following command to ensure the important toopics were active, but unnecessary topics were inactive. Note that `camID` refers to the ID given by the user. Here the existing code and configuration files assume `cam0` for the camera attached to the left hand and `cam1` for the right hand. Furthermore, I used the `serial_no` parameter to ensure the command attached the right camera to the right `camID`.
```bash
ros2 run realsense2_camera realsense2_camera_node --ros-args -r __node:=camID -r __ns:=/camID -p enable_gyro:=true -p enable_accel:=true -p enable_color:=true -p enable_depth:=false -p enable_infra1:=false -p enable_infra2:=false -p unite_imu_method:=2 -p serial_no:=_xxxxxxxxxxxx
```

### Manus driver
The Manus driver can be run using one single command. However, the driver assigns ID's to connected gloves based on the time the gloves connected. My esxiting code assumes the left glove has ID 0, and thus was connected first. The right glove should have ID 1 and should be connected second.

```bash
ros2 run manus_ros2 rawdata_publisher
```


### VINS-Mono

VINS-Mono is executed using two commands. First the feature tracker should be launched, followed by the estimator itself.

```bash
ros2 launch feature_tracker vins_feature_tracker.launch.py
```
```bash
ros2 launch vins_estimator euroc.launch.py
```
### MuJoCo client
The last part to execute is the MuJoCo client, which is done using the following command.
The MuJoCo client also has a few parameters:

* Pointcloud (-p/--Pointcloud): If added to the command, MuJoCo will visualize the feature point cloud published by VINS-Mono. Note that this causes a lot of lag and is very cluttered.
* Skeleton (-s/--Skeleton): Add this to get a window for each hand that viualizes the raw skeleton data of the hands.
* File (-f/--File): Add this followed by the XML file of the scene to load, assuming it is in the `manus_ros2/client_scripts/mink_repo/examples/shadow_hand` folder. Note that you should only put the name of the file in here, without the `.xml` extension. The default scene is `scene_both_hands`, which includes two virtual hands and a few objects to interact with.
* Left (-l/--Left) and Right (-r/--Right): Use this to denote if a hand is excluded in the given file.

Note that you should change file path of the camera model in the existing scene files, such as `manus_ros2/client_scripts/mink_repo/examples/shadow_hand/scene_both_hands.xml`.

```bash
python3 src/manus_ros2/client_scripts/manus_data_viz.py
```

## What happens after execution

### Manus
Manus connects to the two gloves and starts publishing their data on two topics. Note that, as mentioned before, whichever glove is turned on first gets the ID 0, the other will get 1. The code assumes the left glove has ID 0 and the right glove has ID 1.

### Feature Tracker
Next to the preprocessing of the VINS-Mono data, the feature tracker includes code to perform the hand-eye and world frame calibration.
This is done using ArUco markers and this part is executed before VINS-Mono starts.

The hand-eye calibration is done first and involves detecting markers that are attached to the fingers. The transformation between the fingers are then send to the MuJoCo client, which will use them to set a relative pose between the camera and the base of the virtual hand.
Note that this part expects 4 marker scans with specific IDs. If you would like to perform the calibration using less fingers, the code for this can be adjusted in `vins_mono_ros2/feature_tracker/feature_tracker_node.cpp`. The loops in lines 235-247 determine the termination condition for the hand eye calibration and they can be adjusted to expect less markers.

The world frame calibration is done after that. It involves the same process, but now expects a larger marker with ID 0. The transformation between this marker and the camera is then also send to the MuJoCo client, which uses it to offset every camera pose it receives.

After this the feature tracker really starts with preprocessing the data for the estimator. One more thing to note about this process, is that there is an instance of VINS-Mono, and thus for the calibration, running for both the cameras.

### Estimator

Next to the existing code from VINS-Mono, we extended this code to receive the pose of the other camera. This is then used to make sure VINS-Mono ignores feature points that are too close to the other camera and glove. This is done, since the camera and the glove it is attached to is a moving object in the scene, but VINS-Mono expects a static scene.

### MuJoCo

MuJoCo will first show every element in the scene in a default position. When the calibration is ongoing the hand will move with respect to the camera model. When the calibration is done, the camera model will be set to the pose published by VINS-Mono and the robotic hand will follow at the calibrated relative pose.

# Acknowledgement

This project is under the supervision from [Dr. Kailai Li](https://kailaili.github.io/) (main supervisor) and [Qihao Yuan](https://asig-x.github.io/qihao-yuan/). This project is supported in part by the [Comenius Teaching Fellows grant under grant number OFUKV18739](https://www.nwo.nl/en/projects/ofukv18739).