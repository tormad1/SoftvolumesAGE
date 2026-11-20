#pragma once

#include <softvolume/softvolume.hpp>
#include <vector>

namespace softvolume {

struct ExteriorOptions {
    double cellSize = 0.04;
    double clearance = 0.0;
};

struct ExteriorResult {
    Mesh mesh;
    int components = 0;
    std::vector<Diagnostic> diagnostics;
};

//build outer skin surface wrapping one or more closed solids
ExteriorResult buildExteriorSolid(const std::vector<Mesh> &solids, const ExteriorOptions &opts = {});
ExteriorResult buildSkinExterior(const std::vector<Mesh> &solids, const ExteriorOptions &opts = {});

}
