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

//temp anchor idea: just remember nearest bone vertex id
//todo: probably jumps around a lot on coarse bone meshes
struct VertexAnchor {
    Id bone = 0;
    int vertex = -1;
};

double enclosedVolume(const Mesh &mesh);
VertexAnchor attachVertexAnchor(const MeshBone &bone, const Vec3 &point);
Vec3 evaluateVertexAnchor(const MeshBone &bone, const VertexAnchor &anchor);

}
