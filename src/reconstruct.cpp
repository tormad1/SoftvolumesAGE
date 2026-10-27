#include "internal.hpp"
#include "triangle_projection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace softvolume {

bool ReconstructionResult::ok() const {
    for (const auto &d : diagnostics) {
        if (d.error) return false;
    }
    return true;
}

namespace {

//poly smooth min so bone + point spheres blend like metaballs
//https://en.wikipedia.org/wiki/Smooth_maximum
//https://en.wikipedia.org/wiki/Metaballs
double smin(double a, double b, double k) {
    if (k <= 0.0) return std::min(a, b);
    //oops forgot clamp before so h blew up when |a-b| > k
    double h = std::clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0);
    return b * (1.0 - h) + a * h - k * h * (1.0 - h);
}

//super dumb brute force dist to a bone (slow as hell on big bone meshes, fix later)
//https://en.wikipedia.org/wiki/Signed_distance_function
double roughBoneDist(const Bone &bn, const Vec3 &p) {
    if (bn.isDot()) return (p - bn.mesh.vertices[0]).norm();
    double best = std::numeric_limits<double>::infinity();
    const int nv = static_cast<int>(bn.mesh.vertices.size());
    for (const auto &f : bn.mesh.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        const Vec3 &a = bn.mesh.vertices[f[0]];
        const Vec3 &b = bn.mesh.vertices[f[1]];
        const Vec3 &c = bn.mesh.vertices[f[2]];
        Vec3 w = detail::closestBarycentric(p, a, b, c);
        Vec3 q = w[0] * a + w[1] * b + w[2] * c;
        best = std::min(best, (p - q).squaredNorm());
    }
    return best;
}

//build a quick sdf grid around one region using blended spheres
detail::Grid buildBlobGrid(const Region &reg, double cs, double padRad, double blendK) {
    Vec3 lo(1e30, 1e30, 1e30);
    Vec3 hi(-1e30, -1e30, -1e30);
    auto grow = [&](const Vec3 &v) { lo = lo.cwiseMin(v); hi = hi.cwiseMax(v); };
    for (const auto &bn : reg.bones) {
        for (const auto &v : bn.mesh.vertices) grow(v);
    }
    for (const auto &pt : reg.points) grow(pt.position);

    double pad = padRad + blendK + cs * 3.0;
    lo.array() -= pad;
    hi.array() += pad;

    detail::Grid g;
    g.cell = cs;
    g.origin = lo;
    g.size = ((hi - lo) / cs).array().ceil().cast<int>() + 2;
    g.values.resize(static_cast<size_t>(g.size.prod()), 1.0);

    //sample sdf at every grid node (yeah this is O(grid * tris), just testing the idea)
    for (int z = 0; z < g.size.z(); ++z) {
        for (int y = 0; y < g.size.y(); ++y) {
            for (int x = 0; x < g.size.x(); ++x) {
                Vec3 p = g.point(x, y, z);
                double d = 1e30;
                for (const auto &bn : reg.bones) {
                    double bd = roughBoneDist(bn, p) - padRad;
                    d = smin(d, bd, blendK);
                }
                for (const auto &pt : reg.points) {
                    //just giving every point a fixed blob radius for now, tightness ignored lol
                    double pd = (p - pt.position).norm() - padRad;
                    d = smin(d, pd, blendK);
                }
                g.values[g.index(x, y, z)] = d;
            }
        }
    }
    detail::fillInterior(g);
    return g;
}

//bisect iso level on the sdf grid until enclosedVolume is near targetVol
//https://en.wikipedia.org/wiki/Bisection_method
Mesh fitIsoByVolume(const detail::Grid &g, double targetVol, int iters) {
    if (targetVol <= 0.0) return detail::extract(g, 0.0);
    double lo = -0.5;
    double hi = 0.5;
    Mesh best = detail::extract(g, 0.0);
    double curVol = enclosedVolume(best);

    //push bracket out if target is way bigger or smaller
    for (int step = 0; step < 8 && enclosedVolume(detail::extract(g, hi)) < targetVol; ++step) hi *= 2.0;
    for (int step = 0; step < 8 && enclosedVolume(detail::extract(g, lo)) > targetVol; ++step) lo *= 2.0;

    const int nSteps = std::min(iters, 20);
    for (int k = 0; k < nSteps; ++k) {
        double mid = 0.5 * (lo + hi);
        Mesh m = detail::extract(g, mid);
        double vol = enclosedVolume(m);
        if (std::abs(vol - targetVol) < std::abs(curVol - targetVol)) {
            curVol = vol;
            best = std::move(m);
        }
        if (vol < targetVol) lo = mid;
        else hi = mid;
    }
    return best;
}

}

ReconstructionResult reconstruct(const ReconstructionRequest &request) {
    ReconstructionResult res;
    res.diagnostics = validate(request);
    if (!res.ok()) return res;

    //second try: bisect the sdf iso value to match targetVolume
    //hits volume ok-ish now but STILL inflates the wrong side of the bone + ignores tightness (#2)
    //also buildBlobGrid is painfully slow on any real mesh bone because of roughBoneDist (#3)
    const double cs = request.settings.cellSize;
    for (const auto &reg : request.regions) {
        double rad = std::max(cs * 2.0, 0.08);
        double k = rad * 0.75;
        detail::Grid g = buildBlobGrid(reg, cs, rad, k);
        Mesh m = fitIsoByVolume(g, reg.targetVolume, request.settings.maxIterations);

        RegionResult rr;
        rr.id = reg.id;
        rr.volume = enclosedVolume(m);
        rr.mesh = std::move(m);
        res.regions.push_back(std::move(rr));
    }

    if (res.regions.size() == 1) res.exterior = res.regions[0].mesh;
    return res;
}

}
