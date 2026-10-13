#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

namespace age {

using Vec3 = Eigen::Vector3d;
using Face = Eigen::Vector3i;
using Id = int;

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<Face> faces;
    std::vector<Vec3> normals;
};

//flesh point placed around a bone
struct ControlPoint {
    Id id = 0;
    Vec3 position = Vec3::Zero();
    double tightness = 0.0; //0 = loose, 1 = pinned to surface
    bool guide = false;
};

//keeping dot bones and mesh bones seperate for now (might merge later)
//called these psuedo-flesh points in early notes
struct DotBone {
    Id id = 0;
    Vec3 position = Vec3::Zero();
    Id driver = 0;
};

//closed triangualted bone mesh
struct MeshBone {
    Id id = 0;
    Mesh mesh;
};

double enclosedVolume(const Mesh &mesh);

}
