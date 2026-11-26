#include "internal.hpp"
#include "reconstruction/solid_support.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace softvolume::detail {

//fast local surface clip pushing flesh vertices out of penetrating bones during Adaptive poses
int clipSurfaceToBones(Mesh &m, const Region &reg, double pad) {
    if (m.vertices.empty() || reg.bones.empty()) return 0;
    std::vector<SurfaceIndex> bvhs;
    for (const auto &bn : reg.bones) {
        Mesh sol = solidSupport(bn);
        if (!sol.faces.empty()) bvhs.emplace_back(sol);
    }
    if (bvhs.empty()) return 0;

    int pushed = 0;
    for (auto &v : m.vertices) {
        for (const auto &bvh : bvhs) {
            ContactHit hit = bvh.queryContact(v);
            double pen = pad - hit.signedDist;
            if (pen > 0.0 && hit.face >= 0) {
                v = hit.pt + pad * hit.normal;
                pushed++;
            }
        }
    }
    if (pushed > 0) computeNormals(m);
    return pushed;
}

}
