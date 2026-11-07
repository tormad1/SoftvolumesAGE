#include "reconstruction/volume_constraints.hpp"

namespace softvolume::detail {

//3d shoelace sum without clamping negative volumes
//https://en.wikipedia.org/wiki/Shoelace_formula
double signedVolumeRaw(const Mesh &m) {
    if (m.vertices.empty() || m.faces.empty()) return 0.0;
    double sum = 0.0;
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        sum += m.vertices[f[0]].dot(m.vertices[f[1]].cross(m.vertices[f[2]]));
    }
    return sum / 6.0;
}

//derivative of signed tet volume with respect to each vertex position
//https://en.wikipedia.org/wiki/Gradient
//https://en.wikipedia.org/wiki/Shoelace_formula
std::vector<Vec3> volumeGradient(const Mesh &m) {
    std::vector<Vec3> grad(m.vertices.size(), Vec3::Zero());
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];
        grad[f[0]] += b.cross(c) / 3.0;
        grad[f[1]] += c.cross(a) / 3.0;
        grad[f[2]] += a.cross(b) / 3.0;
    }
    return grad;
}

}
