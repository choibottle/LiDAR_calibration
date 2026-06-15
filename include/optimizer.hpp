#pragma once

#include <vector>

#include <Eigen/Dense>

#include "motion_pair.hpp"

struct OptimizationConfig
{
    int max_iterations = 50;

    double convergence_threshold = 1e-8;
};

struct OptimizationResult
{
    bool success = false;

    int iterations = 0;

    double final_cost = 0.0;

    Eigen::Vector3d extrinsic =
        Eigen::Vector3d::Zero();
};

class Optimizer
{
public:

    OptimizationResult Solve(
        const std::vector<MotionPair>& motion_pairs,
        const OptimizationConfig& config =
            OptimizationConfig());

private:

    Eigen::Vector3d ComputeResidual(
        const MotionPair& pair,
        const Eigen::Matrix3d& X) const;

    double ComputeCost(
        const std::vector<MotionPair>& motion_pairs,
        const Eigen::Matrix3d& X) const;
};