#pragma once

#include "softvolume/softvolume.hpp"
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace softvolume::detail {

//stop huge voxel grids from eating all my ram when cellSize is way too small
//fixed int32 overflow by checking bounds in doubles before casting to int
inline bool gridFits(const Vec3 &sz) {
    return sz.allFinite() && sz.minCoeff() >= 1.0 && sz.maxCoeff() <= 2048.0 && sz.prod() <= 4000000.0;
}

inline void requireGrid(std::string_view tag, const Vec3 &sz, double cs) {
    if (gridFits(sz)) return;
    std::ostringstream msg;
    msg << tag << " grid too big (" << sz.x() << " x " << sz.y() << " x " << sz.z() << ") at spacing " << cs << ", limit is 2048 per axis and 4000000 cells";
    throw std::length_error(msg.str());
}

}
