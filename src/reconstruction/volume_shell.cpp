#include "internal.hpp"
#include "reconstruction/surface_metric.hpp"
#include "reconstruction/volume_constraints.hpp"

#include <Eigen/Cholesky>
#include <Eigen/SparseCholesky>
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

//sparse cholesky solver for cotangent + biharmonic shell energy
//https://en.wikipedia.org/wiki/Sparse_matrix
//https://en.wikipedia.org/wiki/Cholesky_decomposition
struct SurfaceEnergy {
    using SpMat = Eigen::SparseMatrix<double>;
    SpMat base;
    Eigen::VectorXd mass;
    Eigen::SimplicialLDLT<SpMat> ldlt;
    bool ready = false;

    void init(const Mesh &m, double bendScale = 0.25) {
        SurfaceMetric sm = SurfaceMetric::build(m);
        double h2 = sm.totalArea / std::max(1, static_cast<int>(m.faces.size()));
        double bendW = std::max(h2 * bendScale, 1e-6);
        base = sm.energy(1.0, bendW);
        mass = sm.mass;
    }

    bool factor(const Eigen::VectorXd &diagExtra) {
        SpMat A = base;
        for (int i = 0; i < diagExtra.size(); ++i) A.coeffRef(i, i) += diagExtra[i];
        A.makeCompressed();
        ldlt.compute(A);
        ready = (ldlt.info() == Eigen::Success);
        return ready;
    }

    Eigen::MatrixXd solve(const Eigen::MatrixXd &rhs) const { return ldlt.solve(rhs); }
};

}

//shell solver migrating from dense LDLT to sparse SimplicialLDLT
Mesh solveVolumeShell(const Region &reg, const Mesh &seed, double targetVol, int maxIters) {
    Mesh m = seed;
    if (m.vertices.empty() || m.faces.empty()) return m;
    const int nv = static_cast<int>(m.vertices.size());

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

    //testing sparse path first, keeping dense path below until im sure sparse matches
    constexpr bool useSparse = true;
    const int iters = std::max(1, std::min(maxIters, 10));

    if (useSparse) {
        SurfaceEnergy en;
        en.init(m);
        Eigen::VectorXd extra = 1e-3 * en.mass;
        for (size_t k = 0; k < reg.points.size(); ++k) {
            int vi = ptVert[k];
            if (vi < 0) continue;
            double ks = tightnessStiff(reg.points[k].tightness);
            if (ks > 0.0) extra[vi] += ks * std::max(en.mass[vi], 1e-6);
        }
        if (en.factor(extra)) {
            Eigen::MatrixXd baseRest = en.base * rest;
            for (int it = 0; it < iters; ++it) {
                Eigen::MatrixXd rhs = baseRest;
                for (int i = 0; i < nv; ++i) rhs.row(i) += (1e-3 * en.mass[i]) * m.vertices[i].transpose();
                for (size_t k = 0; k < reg.points.size(); ++k) {
                    int vi = ptVert[k];
                    if (vi < 0) continue;
                    double ks = tightnessStiff(reg.points[k].tightness);
                    if (ks > 0.0) rhs.row(vi) += (ks * std::max(en.mass[vi], 1e-6)) * reg.points[k].position.transpose();
                }
                Eigen::MatrixXd sol = en.solve(rhs);
                for (int i = 0; i < nv; ++i) m.vertices[i] = sol.row(i).transpose();
                projectVolumeContacts(m, contacts, targetVol, 8);
            }
            computeNormals(m);
            return m;
        }
    }

    //old dense fallback left around for comparing results
    SurfaceMetric sm = SurfaceMetric::build(m);
    double h2 = sm.totalArea / std::max(1, static_cast<int>(m.faces.size()));
    double bendW = std::max(h2 * 0.25, 1e-6);
    Eigen::MatrixXd baseA = Eigen::MatrixXd(sm.energy(1.0, bendW));
    for (int i = 0; i < nv; ++i) baseA(i, i) += 1e-3 * sm.mass[i];

    for (int it = 0; it < iters; ++it) {
        Eigen::MatrixXd A = baseA;
        Eigen::MatrixXd rhs(nv, 3);
        for (int i = 0; i < nv; ++i) rhs.row(i) = (1e-3 * sm.mass[i]) * m.vertices[i].transpose();
        rhs += (baseA - Eigen::MatrixXd(sm.mass.asDiagonal() * 1e-3)) * rest;
        for (size_t k = 0; k < reg.points.size(); ++k) {
            int vi = ptVert[k];
            if (vi < 0) continue;
            double ks = tightnessStiff(reg.points[k].tightness);
            if (ks <= 0.0) continue;
            double w = ks * std::max(sm.mass[vi], 1e-6);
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
