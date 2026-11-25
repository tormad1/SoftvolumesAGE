#pragma once

#include "softvolume/softvolume.hpp"
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>
#include <algorithm>
#include <cmath>
#include <vector>

namespace softvolume::detail {

//cotangent laplacian and lumped barycentric mass matrix on a triangle mesh
//https://en.wikipedia.org/wiki/Discrete_Laplace_operator
//https://en.wikipedia.org/wiki/Cotangent
//https://en.wikipedia.org/wiki/Finite_element_method
struct SurfaceMetric {
    using SpMat = Eigen::SparseMatrix<double>;

    SpMat L;
    SpMat B;
    Eigen::VectorXd mass;
    double totalArea = 0.0;

    static SurfaceMetric build(const Mesh &m) {
        SurfaceMetric sm;
        const int nv = static_cast<int>(m.vertices.size());
        sm.L.resize(nv, nv);
        sm.B.resize(nv, nv);
        sm.mass = Eigen::VectorXd::Zero(nv);
        if (nv == 0 || m.faces.empty()) return sm;

        std::vector<Eigen::Triplet<double>> trips;
        trips.reserve(m.faces.size() * 12);

        auto addEdge = [&](int i, int j, double w) {
            trips.emplace_back(i, i, w);
            trips.emplace_back(j, j, w);
            trips.emplace_back(i, j, -w);
            trips.emplace_back(j, i, -w);
        };

        for (const auto &f : m.faces) {
            const int i0 = f[0], i1 = f[1], i2 = f[2];
            if (i0 < 0 || i1 < 0 || i2 < 0 || i0 >= nv || i1 >= nv || i2 >= nv) continue;
            const Vec3 &p0 = m.vertices[i0];
            const Vec3 &p1 = m.vertices[i1];
            const Vec3 &p2 = m.vertices[i2];

            double area2 = (p1 - p0).cross(p2 - p0).norm();
            double area = 0.5 * area2;
            sm.totalArea += area;
            sm.mass[i0] += area / 3.0;
            sm.mass[i1] += area / 3.0;
            sm.mass[i2] += area / 3.0;

            //fixed obtuse and sliver triangles blowing up cotangent with clamping and area floor
            auto cotAt = [&](const Vec3 &v, const Vec3 &u0, const Vec3 &u1) -> double {
                Vec3 a = u0 - v;
                Vec3 b = u1 - v;
                double sinLen = a.cross(b).norm();
                if (sinLen <= 1e-12) return 0.0;
                return std::clamp(a.dot(b) / sinLen, 0.0, 1e3);
            };

            addEdge(i1, i2, 0.5 * cotAt(p0, p1, p2));
            addEdge(i2, i0, 0.5 * cotAt(p1, p2, p0));
            addEdge(i0, i1, 0.5 * cotAt(p2, p0, p1));
        }

        double minM = std::max(sm.totalArea / std::max(1, nv) * 1e-6, 1e-12);
        for (int i = 0; i < nv; ++i) sm.mass[i] = std::max(sm.mass[i], minM);

        sm.L.setFromTriplets(trips.begin(), trips.end());
        sm.L.makeCompressed();

        //biharmonic bending energy B = L * M^-1 * L so point pulls make smooth domes instead of pointy tents
        //https://en.wikipedia.org/wiki/Biharmonic_equation
        Eigen::VectorXd invM = sm.mass.cwiseInverse();
        sm.B = (sm.L * invM.asDiagonal() * sm.L).pruned(1e-14);
        sm.B.makeCompressed();
        return sm;
    }

    SpMat energy(double memW, double bendW) const {
        SpMat A = memW * L + bendW * B;
        A.makeCompressed();
        return A;
    }
};

//reusable symbolic ordering for SimplicialLDLT across poses sharing the same mesh connectivity
//https://en.wikipedia.org/wiki/Cholesky_decomposition
struct PoseFactors {
    using SpMat = Eigen::SparseMatrix<double>;
    Eigen::SimplicialLDLT<SpMat> ldlt;
    int analyzedRows = 0;
    Eigen::Index analyzedNnz = 0;
    bool ready = false;

    bool factor(const SpMat &A) {
        if (analyzedRows != A.rows() || analyzedNnz != A.nonZeros()) {
            ldlt.analyzePattern(A);
            analyzedRows = static_cast<int>(A.rows());
            analyzedNnz = A.nonZeros();
        }
        ldlt.factorize(A);
        ready = (ldlt.info() == Eigen::Success);
        return ready;
    }

    Eigen::MatrixXd solve(const Eigen::MatrixXd &rhs) const { return ldlt.solve(rhs); }
    Eigen::VectorXd solveVec(const Eigen::VectorXd &rhs) const { return ldlt.solve(rhs); }
};

}
