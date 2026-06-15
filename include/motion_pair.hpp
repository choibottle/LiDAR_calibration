#pragma once

#include <Eigen/Dense>

struct MotionPair
{
    Eigen::Matrix3d A;
    Eigen::Matrix3d C;
};