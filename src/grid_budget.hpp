#pragma once

#include "softvolume/softvolume.hpp"
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace softvolume::detail {

//stop huge voxel grids from eating all my ram when cellSize is way too small
inline bool gridFits(const Eigen::Vector3i &sz) {
    int tot = sz.x() * sz.y() * sz.z();
    return sz.minCoeff() >= 1 && sz.maxCoeff() <= 2048 && tot <= 4000000;
}

inline void requireGrid(std::string_view tag, const Eigen::Vector3i &sz, double cs) {
    if (gridFits(sz)) return;
    std::ostringstream msg;
    msg << tag << " grid too big (" << sz.x() << " x " << sz.y() << " x " << sz.z() << ") at spacing " << cs << ", limit is 2048 per axis and 4000000 cells";
    throw std::length_error(msg.str());
}

}
