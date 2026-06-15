#include "data_generator.hpp"

#include <cmath>
#include <random>

#include "se2.hpp"

Dataset DataGenerator::Generate(
    const GeneratorConfig& config)
{
    Dataset dataset;

    //--------------------------------------------------
    // Random Generator
    //--------------------------------------------------

    std::default_random_engine gen(
        config.random_seed);

    std::normal_distribution<double>
        odom_xy_noise(
            0.0,
            config.odom_xy_std);

    std::normal_distribution<double>
        odom_yaw_noise(
            0.0,
            config.odom_yaw_std_deg *
            M_PI / 180.0);

    std::normal_distribution<double>
        lidar_xy_noise(
            0.0,
            config.lidar_xy_std);

    std::normal_distribution<double>
        lidar_yaw_noise(
            0.0,
            config.lidar_yaw_std_deg *
            M_PI / 180.0);

    //--------------------------------------------------
    // Ground Truth Extrinsic
    //--------------------------------------------------

    dataset.X_gt =
        SE2(
            config.gt_tx,
            config.gt_ty,
            config.gt_yaw_deg *
            M_PI / 180.0);

    //--------------------------------------------------
    // Ground Truth Base Trajectory
    //--------------------------------------------------

    dataset.base_poses.reserve(
        config.num_poses);

    for(int i = 0;
        i < config.num_poses;
        i++)
    {
        double t = i * 0.1;

        double x =
            2.0 *
            std::cos(0.1 * t);

        double y =
            2.0 *
            std::sin(0.1 * t);

        double yaw =
            0.1 * t;

        dataset.base_poses.push_back(
            SE2(
                x,
                y,
                yaw));
    }

    //--------------------------------------------------
    // Ground Truth LiDAR Trajectory
    //--------------------------------------------------

    dataset.lidar_poses.reserve(
        config.num_poses);

    for(const auto& Tb :
        dataset.base_poses)
    {
        dataset.lidar_poses.push_back(
            Tb *
            dataset.X_gt);
    }

    //--------------------------------------------------
    // Relative Motion Generation
    //--------------------------------------------------

    for(int i = 0;
        i < config.num_poses -
                config.motion_gap;
        i++)
    {
        int j =
            i +
            config.motion_gap;

        MotionPair pair;

        //----------------------------------------------
        // Ground Truth Relative Motions
        //----------------------------------------------

        Eigen::Matrix3d A_gt =
            dataset.base_poses[i].inverse()
            *
            dataset.base_poses[j];

        Eigen::Matrix3d C_gt =
            dataset.lidar_poses[i].inverse()
            *
            dataset.lidar_poses[j];

        //----------------------------------------------
        // Odometry Noise
        //----------------------------------------------

        Eigen::Matrix3d N_odom =
            SE2(
                odom_xy_noise(gen),
                odom_xy_noise(gen),
                odom_yaw_noise(gen));

        //----------------------------------------------
        // LiDAR Noise
        //----------------------------------------------

        Eigen::Matrix3d N_lidar =
            SE2(
                lidar_xy_noise(gen),
                lidar_xy_noise(gen),
                lidar_yaw_noise(gen));

        //----------------------------------------------
        // Measured Relative Motions
        //----------------------------------------------

        pair.A =
            A_gt *
            N_odom;

        pair.C =
            C_gt *
            N_lidar;

        dataset.motion_pairs.push_back(
            pair);
    }

    return dataset;
}