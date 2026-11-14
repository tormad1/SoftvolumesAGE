#include <softvolume/support_volume.hpp>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace softvolume {
namespace {

//find all z intercepts where vertical line (x, y) crosses triangles of m
void zIntercepts(const Mesh &m, double x, double y, std::vector<double> &zs) {
    zs.clear();
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];

        double minX = std::min({a.x(), b.x(), c.x()});
        double maxX = std::max({a.x(), b.x(), c.x()});
        if (x < minX || x > maxX) continue;
        double minY = std::min({a.y(), b.y(), c.y()});
        double maxY = std::max({a.y(), b.y(), c.y()});
        if (y < minY || y > maxY) continue;

        double det = (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
        if (std::abs(det) <= 1e-14) continue;
        double inv = 1.0 / det;
        double u = ((x - a.x()) * (c.y() - a.y()) - (y - a.y()) * (c.x() - a.x())) * inv;
        double v = ((b.x() - a.x()) * (y - a.y()) - (b.y() - a.y()) * (x - a.x())) * inv;
        if (u >= 0.0 && v >= 0.0 && u + v <= 1.0) {
            zs.push_back((1.0 - u - v) * a.z() + u * b.z() + v * c.z());
        }
    }
    std::sort(zs.begin(), zs.end());
}

//turn sorted entry/exit z hits into solid intervals and sum length
double intervalLength(const std::vector<double> &zs, std::vector<std::pair<double, double>> &spans) {
    spans.clear();
    double len = 0.0;
    for (size_t i = 0; i + 1 < zs.size(); i += 2) {
        double lo = zs[i];
        double hi = zs[i + 1];
        if (hi > lo) {
            spans.emplace_back(lo, hi);
            len += hi - lo;
        }
    }
    return len;
}

double overlapLength(const std::vector<std::pair<double, double>> &a, const std::vector<std::pair<double, double>> &b) {
    double sum = 0.0;
    for (const auto &sa : a) {
        for (const auto &sb : b) {
            double lo = std::max(sa.first, sb.first);
            double hi = std::min(sa.second, sb.second);
            if (hi > lo) sum += hi - lo;
        }
    }
    return sum;
}

}

//2d xy midpoint riemann sum over vertical z columns to measure overlap and net flesh volume
//https://en.wikipedia.org/wiki/Riemann_sum
//https://en.wikipedia.org/wiki/Numerical_integration
SupportVolumeResult measureSupportVolume(const Mesh &boneMesh, const Mesh &fleshMesh, double step) {
    SupportVolumeResult res;
    if (step <= 0.0 || (boneMesh.faces.empty() && fleshMesh.faces.empty())) return res;

    double minX = 1e30, minY = 1e30;
    double maxX = -1e30, maxY = -1e30;
    auto grow = [&](const Mesh &m) {
        for (const auto &v : m.vertices) {
            minX = std::min(minX, v.x());
            minY = std::min(minY, v.y());
            maxX = std::max(maxX, v.x());
            maxY = std::max(maxY, v.y());
        }
    };
    grow(boneMesh);
    grow(fleshMesh);
    if (maxX <= minX || maxY <= minY) return res;

    int nx = std::max(1, static_cast<int>(std::ceil((maxX - minX) / step)));
    int ny = std::max(1, static_cast<int>(std::ceil((maxY - minY) / step)));
    double cellArea = step * step;

    std::vector<double> boneZ, fleshZ;
    std::vector<std::pair<double, double>> boneSpans, fleshSpans;

    for (int iy = 0; iy < ny; ++iy) {
        double y = minY + (iy + 0.5) * step;
        for (int ix = 0; ix < nx; ++ix) {
            double x = minX + (ix + 0.5) * step;
            zIntercepts(boneMesh, x, y, boneZ);
            zIntercepts(fleshMesh, x, y, fleshZ);
            double bl = intervalLength(boneZ, boneSpans);
            double fl = intervalLength(fleshZ, fleshSpans);
            double ov = overlapLength(boneSpans, fleshSpans);
            res.boneVolume += bl * cellArea;
            res.fleshVolume += fl * cellArea;
            res.overlapVolume += ov * cellArea;
            res.columns++;
        }
    }

    res.netFleshVolume = std::max(0.0, res.fleshVolume - res.overlapVolume);
    return res;
}

}
