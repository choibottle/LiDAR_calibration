#include "optimizer.hpp"

#include <iostream>

#include "se2.hpp"

Eigen::Vector3d Optimizer::ComputeResidual(
    const MotionPair& pair,
    const Eigen::Matrix3d& X) const
{
    Eigen::Matrix3d E =
        pair.A *
        X *
        pair.C.inverse() *
        X.inverse();

    Eigen::Vector3d r =
        LogSE2(E);

    r(2) =
        NormalizeAngle(
            r(2));

    return r;
}

double Optimizer::ComputeCost(
    const std::vector<MotionPair>& motion_pairs,
    const Eigen::Matrix3d& X) const
{
    double cost = 0.0;

    for(const auto& pair :
        motion_pairs)
    {
        Eigen::Vector3d r =
            ComputeResidual(
                pair,
                X);

        cost +=
            r.squaredNorm();
    }

    return cost;
}

OptimizationResult Optimizer::Solve(
    const std::vector<MotionPair>& motion_pairs,
    const OptimizationConfig& config)
{
    OptimizationResult result;

    //--------------------------------------------------
    // Initial Guess
    //--------------------------------------------------

    Eigen::Vector3d x;

    x << 0.25, 0.15, 8.0 * M_PI / 180.0;

    const double eps =
        1e-6;

    //--------------------------------------------------
    // Gauss-Newton
    //--------------------------------------------------

    for(int iter=0;
        iter<config.max_iterations;
        iter++)
    {
        Eigen::Matrix3d H =
            Eigen::Matrix3d::Zero();

        Eigen::Vector3d g =
            Eigen::Vector3d::Zero();

        double total_cost =
            0.0;

        for(const auto& pair :
            motion_pairs)
        {
            Eigen::Matrix3d X =
                SE2(
                    x(0),
                    x(1),
                    x(2));

            Eigen::Vector3d r =
                ComputeResidual(
                    pair,
                    X);

            total_cost +=
                r.squaredNorm();

            //------------------------------------------
            // Numerical Jacobian
            //------------------------------------------

            Eigen::Matrix3d J;

            for(int k=0;k<3;k++)
            {
                Eigen::Vector3d x_pert =
                    x;

                x_pert(k) += eps;

                Eigen::Matrix3d X_pert =
                    SE2(
                        x_pert(0),
                        x_pert(1),
                        x_pert(2));

                Eigen::Vector3d r_pert =
                    ComputeResidual(
                        pair,
                        X_pert);

                J.col(k) =
                    (r_pert - r)
                    / eps;
            }

            H +=
                J.transpose() * J;

            g +=
                J.transpose() * r;
        }

        Eigen::Vector3d dx =
            -H.ldlt().solve(g);

        x += dx;

        x(2) =
            NormalizeAngle(
                x(2));

        std::cout
            << "iter "
            << iter
            << " cost "
            << total_cost
            << " dx_norm "
            << dx.norm()
            << std::endl;

        if(dx.norm() <
            config.convergence_threshold)
        {
            result.success =
                true;

            result.iterations =
                iter + 1;

            result.final_cost =
                total_cost;

            result.extrinsic =
                x;

            return result;
        }
    }

    result.success = false;

    result.extrinsic = x;

    return result;
}