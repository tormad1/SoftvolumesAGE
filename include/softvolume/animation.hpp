#pragma once

#include <softvolume/softvolume.hpp>
#include <vector>

namespace softvolume {

enum class SkinQuality {
    Checked,
    Visual,
};

//additional solid such as a muscle that shapes exterior skin without taking flesh volume
struct ExtraSolid {
    Id id = 0;
    Id ownerRegion = 0;
    Mesh mesh;
};

struct SkinRequest {
    std::vector<RegionResult> flesh;
    std::vector<Bone> bones;
    std::vector<ExtraSolid> extraSolids;
    SkinQuality quality = SkinQuality::Checked;
    double cellSize = 0.04;
    double clearance = 0.0;
};

struct SkinResult {
    Mesh skin;
    std::vector<Diagnostic> diagnostics;
    bool ok() const;
};

//wrap exterior skin around flesh shells, closed bones, and extra solids
SkinResult wrapSkin(const SkinRequest &req);

}
