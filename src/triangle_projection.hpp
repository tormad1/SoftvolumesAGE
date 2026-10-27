#pragma once

#include "softvolume/softvolume.hpp"

namespace softvolume::detail {

//closest point on triangle in barycentric coords via voronoi feature regions (ericson rtcd 5.1.5)
//https://en.wikipedia.org/wiki/Barycentric_coordinate_system
//https://en.wikipedia.org/wiki/Voronoi_diagram
inline Vec3 closestBarycentric(const Vec3 &p, const Vec3 &a, const Vec3 &b, const Vec3 &c) {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;

    //vertex region outside A
    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) return Vec3(1.0, 0.0, 0.0);

    //vertex region outside B
    const Vec3 bp = p - b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) return Vec3(0.0, 1.0, 0.0);

    //edge region AB
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        return Vec3(1.0 - v, v, 0.0);
    }

    //vertex region outside C
    const Vec3 cp = p - c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) return Vec3(0.0, 0.0, 1.0);

    //edge region AC
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        return Vec3(1.0 - w, 0.0, w);
    }

    //edge region BC
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return Vec3(0.0, 1.0 - w, w);
    }

    //inside face region
    const double denom = va + vb + vc;
    if (denom <= 0.0) return Vec3(1.0, 0.0, 0.0);
    const double inv = 1.0 / denom;
    const double v = vb * inv;
    const double w = vc * inv;
    return Vec3(1.0 - v - w, v, w);
}

}
