#pragma once

#include "softvolume/softvolume.hpp"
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
    Eigen::VectorXd mass;
    double totalArea = 0.0;

    static SurfaceMetric build(const Mesh &m) {
        SurfaceMetric sm;
        const int nv = static_cast<int>(m.vertices.size());
        sm.L.resize(nv, nv);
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

            auto cotAt = [&](const Vec3 &v, const Vec3 &u0, const Vec3 &u1) -> double {
                Vec3 a = u0 - v;
                Vec3 b = u1 - v;
                return a.dot(b) / a.cross(b).norm();
            };

            addEdge(i1, i2, 0.5 * cotAt(p0, p1, p2));
            addEdge(i2, i0, 0.5 * cotAt(p1, p2, p0));
            addEdge(i0, i1, 0.5 * cotAt(p2, p0, p1));
        }

        double minM = std::max(sm.totalArea / std::max(1, nv) * 1e-6, 1e-12);
        for (int i = 0; i < nv; ++i) sm.mass[i] = std::max(sm.mass[i], minM);

        sm.L.setFromTriplets(trips.begin(), trips.end());
        sm.L.makeCompressed();
        return sm;
    }
};

}
