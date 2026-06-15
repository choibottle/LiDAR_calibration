# LiDAR Calibration

A simple C++ project for testing 2D LiDAR-to-base extrinsic calibration using synthetic data.

## Overview

This project generates synthetic motion data for:

- Robot base motion (odometry)
- LiDAR motion (scan matching)

and estimates the 2D extrinsic parameters between the robot base frame and the LiDAR frame.

The calibration problem is formulated as:

\[
A X = X C
\]

where:

- A : relative motion from odometry
- C : relative motion from LiDAR scan matching
- X : LiDAR-to-base extrinsic transform

## Features

- SE(2) pose representation
- Synthetic trajectory generation
- Configurable odometry noise
- Configurable LiDAR noise
- Gauss-Newton optimization
- Ground-truth comparison

## Project Structure

```text
.
├── include/
│   ├── se2.hpp
│   ├── motion_pair.hpp
│   ├── data_generator.hpp
│   └── optimizer.hpp
│
├── src/
│   ├── data_generator.cpp
│   └── optimizer.cpp
│
├── main.cpp
├── CMakeLists.txt
└── README.md
```

## Build

```bash
mkdir build
cd build

cmake ..
make -j
```

## Run

```bash
./test_calibration
```

## Dependencies

- C++17
- Eigen3
- CMake >= 3.16

## Status

Work in progress.

Current implementation includes:

- Synthetic dataset generation
- Initial Gauss-Newton optimizer

Future work:

- Robust cost functions
- Ceres Solver implementation
- ROS2 integration
- YAML configuration
- Automatic calibration workflow