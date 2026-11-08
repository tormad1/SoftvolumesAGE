#include "internal.hpp"
#include "reconstruction/surface_metric.hpp"
#include "reconstruction/volume_constraints.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

namespace softvolume::detail {

namespace {

//map tightness in [0, 1) to spring stiffness t / (1 - t); t >= 1 becomes an exact hard pin
double tightnessStiff(double t) {
    double c = std::clamp(t, 0.0, 1.0);
    if (c >= 1.0 - 1e-6) return 1e6;
    return c / (1.0 - c);
}

}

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

    //find closest shell vertex for each control point and build contact list
    std::vector<int> ptVert(reg.points.size(), -1);
    std::vector<ShellContact> contacts;
    contacts.reserve(reg.points.size());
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
        if (best >= 0) {
            Vec3 n = (best < static_cast<int>(m.normals.size()) && m.normals[best].norm() > 1e-9) ? m.normals[best] : Vec3(0.0, 1.0, 0.0);
            bool hardPin = reg.points[k].tightness >= 1.0 - 1e-6;
            contacts.push_back({best, reg.points[k].position, n, hardPin});
        }
    }

    const int iters = std::max(1, std::min(maxIters, 10));
    for (int it = 0; it < iters; ++it) {
        Eigen::MatrixXd A = baseA;
        Eigen::MatrixXd rhs(nv, 3);
        for (int i = 0; i < nv; ++i) rhs.row(i) = (1e-3 * sm.mass[i]) * m.vertices[i].transpose();
        rhs += (baseA - Eigen::MatrixXd(sm.mass.asDiagonal() * 1e-3)) * rest;

        //apply t/(1-t) stiffness for soft controls and strong penalty + exact pin for t == 1
        for (size_t k = 0; k < reg.points.size(); ++k) {
            int vi = ptVert[k];
            if (vi < 0) continue;
            double kStiff = tightnessStiff(reg.points[k].tightness);
            if (kStiff <= 0.0) continue;
            double w = kStiff * std::max(sm.mass[vi], 1e-6);
            A(vi, vi) += w;
            rhs.row(vi) += w * reg.points[k].position.transpose();
        }

        Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
        if (ldlt.info() != Eigen::Success) break;
        Eigen::MatrixXd sol = ldlt.solve(rhs);

        for (int i = 0; i < nv; ++i) m.vertices[i] = sol.row(i).transpose();
        projectVolumeContacts(m, contacts, targetVol, 8);
    }

    computeNormals(m);
    return m;
}

}
