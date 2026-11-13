#pragma once

#include "softvolume/softvolume.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace softvolume::detail {

//stop huge voxel grids from eating all my ram when cellSize is way too small
//also guard against tiny cellSize producing inf or overflowing int32 when cast
inline bool gridFits(const Vec3 &sz) {
    if (!sz.allFinite()) return false;
    if (sz.minCoeff() < 1.0 || sz.maxCoeff() > 2048.0) return false;
    double prod = sz.x() * sz.y() * sz.z();
    return std::isfinite(prod) && prod <= 4000000.0;
}

inline void requireGrid(std::string_view tag, const Vec3 &sz, double cs) {
    if (gridFits(sz)) return;
    std::ostringstream msg;
    msg << tag << " grid too big (" << sz.x() << " x " << sz.y() << " x " << sz.z() << ") at spacing " << cs << ", limit is 2048 per axis and 4000000 cells";
    //suggest a coarser spacing that would actually fit in budget
    if (sz.allFinite() && sz.minCoeff() >= 1.0 && std::isfinite(cs) && cs > 0.0) {
        double scale = std::max(sz.maxCoeff() / 2048.0, std::cbrt((sz.x() * sz.y() * sz.z()) / 4000000.0));
        if (std::isfinite(scale) && scale > 1.0) msg << ", try cellSize >= " << (cs * scale * 1.05);
    }
    throw std::length_error(msg.str());
}

}
