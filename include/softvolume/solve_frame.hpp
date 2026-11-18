#pragma once

#include <softvolume/softvolume.hpp>
#include <cmath>

namespace softvolume {

//local coordinate frame to avoid floating point precision loss at huge world coordinates
//https://en.wikipedia.org/wiki/Rigid_transformation
struct SolveFrame {
    Vec3 origin = Vec3::Zero();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    double scale = 1.0;

    bool valid() const {
        if (!origin.allFinite() || !rotation.allFinite() || !std::isfinite(scale) || scale <= 0.0) return false;
        Eigen::Matrix3d err = rotation.transpose() * rotation - Eigen::Matrix3d::Identity();
        return err.norm() <= 1e-5 && rotation.determinant() > 0.5;
    }

    Vec3 toLocal(const Vec3 &world) const { return (rotation.transpose() * (world - origin)) * scale; }
    Vec3 toWorld(const Vec3 &local) const { return origin + rotation * (local / scale); }
};

ReconstructionResult reconstructInFrame(const ReconstructionRequest &req, const SolveFrame &frame);

}
