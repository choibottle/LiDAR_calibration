#pragma once

#include <vector>

#include <Eigen/Dense>

#include "motion_pair.hpp"

struct GeneratorConfig
{
    unsigned int random_seed = 0;
    
    // Number of poses
    int num_poses = 300;

    // Ground Truth Extrinsic
    double gt_tx = 0.20;
    double gt_ty = 0.10;
    double gt_yaw_deg = 10.0;

    // Relative motion interval
    int motion_gap = 10;

    // Noise
    double odom_xy_std = 0.003;
    double odom_yaw_std_deg = 0.1;

    double lidar_xy_std = 0.005;
    double lidar_yaw_std_deg = 0.2;
    
};

struct Dataset
{
    Eigen::Matrix3d X_gt;

    std::vector<Eigen::Matrix3d> base_poses;

    std::vector<Eigen::Matrix3d> lidar_poses;

    std::vector<MotionPair> motion_pairs;
};

class DataGenerator
{
public:

    static Dataset Generate(
        const GeneratorConfig& config);
};