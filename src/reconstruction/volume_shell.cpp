#include "internal.hpp"
#include "reconstruction/surface_metric.hpp"
#include "reconstruction/volume_constraints.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

namespace softvolume::detail {

//shell solver using cotangent membrane + biharmonic bending and dense Eigen LDLT
//https://en.wikipedia.org/wiki/Cholesky_decomposition
//warning: dense MatrixXd blows up ram and takes ages past ~1500 verts, need sparse soon (issue 7)
Mesh solveVolumeShell(const Region &reg, const Mesh &seed, double targetVol, int maxIters) {
    Mesh m = seed;
    if (m.vertices.empty() || m.faces.empty()) return m;
    const int nv = static_cast<int>(m.vertices.size());

    SurfaceMetric sm = SurfaceMetric::build(m);
    double h2 = sm.totalArea / std::max(1, static_cast<int>(m.faces.size()));
    double bendW = std::max(h2 * 0.25, 1e-6);

    Eigen::MatrixXd baseA = Eigen::MatrixXd(sm.energy(1.0, bendW));
    for (int i = 0; i < nv; ++i) baseA(i, i) += 1e-3 * sm.mass[i];

    Eigen::MatrixXd rest(nv, 3);
    for (int i = 0; i < nv; ++i) rest.row(i) = m.vertices[i].transpose();

    //find closest shell vertex for each control point
    std::vector<int> ptVert(reg.points.size(), -1);
    for (size_t k = 0; k < reg.points.size(); ++k) {
        int best = -1;
        double bestD2 = std::numeric_limits<double>::infinity();
        for (int i = 0; i < nv; ++i) {
            double d2 = (m.vertices[i] - reg.points[k].position).squaredNorm();
            if (d2 < bestD2) {
                bestD2 = d2;
                best = i;
            }
        }
        ptVert[k] = best;
    }

    const int iters = std::max(1, std::min(maxIters, 8));
    for (int it = 0; it < iters; ++it) {
        Eigen::MatrixXd A = baseA;
        Eigen::MatrixXd rhs(nv, 3);
        for (int i = 0; i < nv; ++i) rhs.row(i) = (1e-3 * sm.mass[i]) * m.vertices[i].transpose();

        //soft spring pulls toward control points for now
        for (size_t k = 0; k < reg.points.size(); ++k) {
            int vi = ptVert[k];
            if (vi < 0) continue;
            double w = (0.5 + 20.0 * reg.points[k].tightness) * sm.mass[vi];
            A(vi, vi) += w;
            rhs.row(vi) += w * reg.points[k].position.transpose();
        }

        //add rest smoothness target
        rhs += (baseA - Eigen::MatrixXd(sm.mass.asDiagonal() * 1e-3)) * rest;

        Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
        if (ldlt.info() != Eigen::Success) break;
        Eigen::MatrixXd sol = ldlt.solve(rhs);

        for (int i = 0; i < nv; ++i) m.vertices[i] = sol.row(i).transpose();
        if (targetVol > 0.0) matchVolume(m, targetVol, 6);
    }

    computeNormals(m);
    return m;
}

}
