#include "internal.hpp"
#include "reconstruction/solid_support.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace softvolume::detail {

//fast local surface clip pushing flesh vertices out of penetrating bones during Adaptive poses
int clipSurfaceToBones(Mesh &m, const Region &reg, double pad) {
    if (m.vertices.empty() || reg.bones.empty()) return 0;
    struct BoneSurface {
        SurfaceIndex bvh;
        Eigen::AlignedBox3d bounds;
    };
    std::vector<BoneSurface> surfaces;
    surfaces.reserve(reg.bones.size());
    for (const auto &bn : reg.bones) {
        Mesh sol = solidSupport(bn);
        if (sol.faces.empty()) continue;
        Eigen::AlignedBox3d bounds;
        for (const auto &v : sol.vertices) bounds.extend(v);
        bounds.min().array() -= std::max(pad, 0.0);
        bounds.max().array() += std::max(pad, 0.0);
        surfaces.push_back({SurfaceIndex(sol), bounds});
    }
    if (surfaces.empty()) return 0;

    int pushed = 0;
    for (auto &v : m.vertices) {
        for (const auto &surface : surfaces) {
            //outside the padded bounds, the bone cannot push this vertex
            if (!surface.bounds.contains(v)) continue;
            ContactHit hit = surface.bvh.queryContact(v);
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
