#pragma once

#include <Eigen/Dense>
#include <cmath>

inline Eigen::Matrix3d SE2(
    double x,
    double y,
    double yaw)
{
    Eigen::Matrix3d T =
        Eigen::Matrix3d::Identity();

    double c = cos(yaw);
    double s = sin(yaw);

    T(0,0)=c;
    T(0,1)=-s;
    T(1,0)=s;
    T(1,1)=c;

    T(0,2)=x;
    T(1,2)=y;

    return T;
}

inline Eigen::Vector3d LogSE2(
    const Eigen::Matrix3d& T)
{
    double x = T(0,2);
    double y = T(1,2);

    double yaw =
        atan2(
            T(1,0),
            T(0,0));

    return Eigen::Vector3d(
        x,
        y,
        yaw);
}

inline double NormalizeAngle(
    double angle)
{
    while(angle > M_PI)
    {
        angle -= 2.0 * M_PI;
    }

    while(angle < -M_PI)
    {
        angle += 2.0 * M_PI;
    }

    return angle;
}