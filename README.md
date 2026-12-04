# Stereo Vision Module for Pose Estimation

A stereo vision camera system designed to reduce pose ambiguity in BoilerBots' Perspective-n-Point (PnP) pose estimation algorithm. Uses two Basler Ace 2 cameras with a ROS 2 video replay module and an OpenCV Semi-Global Block Matching disparity estimation module. Depth measurements are compared with PnP armor plate pose candidates, and the closest match is selected.

This repository currently includes:
- A Python script that provides diagnostic information about connected Basler Ace 2 camera modules.
- A Python script that captures and saves MP4 and RAW stereo video from Basler Ace 2 cameras. Timing information and metadata are also saved.
- A ROS 2 pipeline (`prerecorded_stereo_diagnostic_pipeline`) that replays saved stereo video in real time, performs stereo depth calculations, and generates an output disparity map and depth heatmap.

## Background

Perspective-n-Point (PnP) algorithms are effective for pose estimation of RoboMaster armor plates, but they encounter the issue of pose ambiguity. This occurs when two different 3D orientations of an object result in near-identical 2D projections, causing the PnP algorithm to generate multiple pose candidates. It then has to determine which one is more accurate.

This project explores the possibility of using a stereo camera system to resolve pose ambiguity. A stereo camera system compares both input images to estimate the relative depth of objects in the scene. This 3D depth information can be compared with multiple pose candidates, helping resolve the pose ambiguity problem. The pose that agrees most closely with the depth measurements is likely the more accurate pose.

## Project Status

The current implementation includes stereo video acquisition, video replay, and disparity estimation using OpenCV StereoSGBM. Stereo calibration, image rectification, and integration with the PnP pose estimation pipeline will be explored next semester (Spring 2027).

## Contributors

Developed as part of BoilerBots at Purdue University.

- **[Silas Lovett](https://github.com/lermonade)** · [LinkedIn](https://linkedin.com/in/silas-lovett) — Stereo vision pipeline, camera acquisition, and disparity estimation.
- **[Manya Jain](https://github.com/manyaj-08)** · [LinkedIn](https://www.linkedin.com/in/manya-jain-66443a385/) — PnP algorithm isolation and experimentation.
- **[Sarah Xiong](https://github.com/suluuy)** · [LinkedIn](https://www.linkedin.com/in/yuhan-xiong-56b757373/) — Camera mount CAD, 3D printing.

## Test Dataset

Sample stereo recordings are available in the
[Releases](https://github.com/PurdueRM/vip-stereo-vision/releases/tag/v1.0.0) section.

Download the assets and place them in `test_input/`
before running the prerecorded stereo pipeline.

## Python Camera Utilities Setup

### Prerequisites

- Ubuntu 22.04
- Python 3.10+
- Basler Ace 2 cameras

### 1. Create a virtual environment

From the repository root:

```bash
sudo apt install python3-venv

python3 -m venv .venv
source .venv/bin/activate
```

### 2. Install Python dependencies

```bash
pip install --upgrade pip
pip install pypylon numpy opencv-python
```

### 3. Run the camera discovery script

Connect the Basler cameras and run:

```bash
python3 camera_discovery.py
```

The script lists detected cameras, their serial numbers, configuration, and available pixel formats.

### 4. Record stereo video

Run the recording script with a desired recording duration in seconds:

```bash
python3 camera_recorder.py 10
```

Optional arguments:

```bash
python3 camera_recorder.py 10 --fps 30
```

You can also specify camera serial numbers:

```bash
python3 camera_recorder.py 10 \
    --left-serial LEFT_SERIAL \
    --right-serial RIGHT_SERIAL
```

Recordings are saved under the script's `videos/` directory, in a timestamped folder containing the RAW files, timestamp CSVs, MP4 files, and metadata.

When finished using the Python utilities:

```bash
deactivate
```

**Note:** The `pypylon` package includes the pylon runtime, but installing Basler's [pylon Software Suite](https://www.baslerweb.com/en/software/pylon/) is recommended for camera drivers and USB 3.0 access on Linux.

## ROS 2 Pipeline Setup Instructions

### Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- C++20-compatible compiler
- CMake 3.8+
- OpenCV 4.x
- `colcon` and ROS 2 build tools

### 1. Clone the repository

```bash
git clone <repository-url>
cd vip-stereo-vision
```

### 2. Install dependencies

```bash
sudo apt update
sudo apt install -y \
    build-essential \
    cmake \
    python3-colcon-common-extensions \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-message-filters \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    libopencv-dev
```

Source ROS 2 Humble:

```bash
source /opt/ros/humble/setup.bash
```

### 3. Build the package

```bash
colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

### 4. Run the pipeline

Place the stereo video pair and corresponding timestamp metadata in `[root]/test_input`:

```text
[root]/test_input/left_timestamps.csv
[root]/test_input/left.raw
[root]/test_input/right_timestamps.csv
[root]/test_input/right.raw
```

Run the following command from the repository root:

```bash
ros2 launch stereo_pipeline prerecorded_stereo_diagnostic_pipeline.launch.py \
    left_video:=test_input/left.raw \
    right_video:=test_input/right.raw
```

The pipeline replays the stereo recordings, computes disparity, and saves the output videos in `[root]/output`.