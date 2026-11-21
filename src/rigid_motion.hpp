#pragma once

#include "softvolume/softvolume.hpp"
#include <Eigen/SVD>
#include <vector>

namespace softvolume::detail {

struct RigidMotion {
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Vec3 translation = Vec3::Zero();

    Vec3 apply(const Vec3 &p) const { return rotation * p + translation; }
};

//optimal least squares rigid transform mapping src points onto dst points (kabsch algorithm)
//https://en.wikipedia.org/wiki/Kabsch_algorithm
//https://en.wikipedia.org/wiki/Singular_value_decomposition
inline RigidMotion fitRigidMotion(const std::vector<Vec3> &src, const std::vector<Vec3> &dst) {
    RigidMotion rm;
    const size_t n = std::min(src.size(), dst.size());
    if (n == 0) return rm;

    Vec3 cSrc = Vec3::Zero();
    Vec3 cDst = Vec3::Zero();
    for (size_t i = 0; i < n; ++i) {
        cSrc += src[i];
        cDst += dst[i];
    }
    cSrc /= static_cast<double>(n);
    cDst /= static_cast<double>(n);

    if (n < 3) {
        rm.translation = cDst - cSrc;
        return rm;
    }

    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < n; ++i) H += (src[i] - cSrc) * (dst[i] - cDst).transpose();

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d V = svd.matrixV();
    Eigen::Matrix3d Ut = svd.matrixU().transpose();
    //guard against improper reflection (det == -1) on planar or symmetric point clouds
    if ((V * Ut).determinant() < 0.0) V.col(2) *= -1.0;
    Eigen::Matrix3d R = V * Ut;
    rm.rotation = R;
    rm.translation = cDst - R * cSrc;
    return rm;
}

}
