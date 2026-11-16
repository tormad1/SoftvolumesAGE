#pragma once

#include <softvolume/softvolume.hpp>
#include <vector>

namespace softvolume {

struct CoupledGroup {
    std::vector<int> regionIndices;
    Region assembled;
    double maxAliasGap = 0.0;
};

struct CouplingLayout {
    std::vector<CoupledGroup> groups;
    std::vector<Diagnostic> diagnostics;
};

//group explicitly coupled regions via disjoint set union while keeping uncoupled modules separate
CouplingLayout resolveCouplings(const ReconstructionRequest &req);

}
