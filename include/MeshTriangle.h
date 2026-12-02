#ifndef MESH_TRIANGLE_H
#define MESH_TRIANGLE_H

#include "Object.h"
#include "AABBTree.h"
#include "Texture.h"
#include <Eigen/Core>
#include <memory>

struct aabb_node;
struct MeshTriangle : aabb_node
{
  public:
    // Pointer to mesh vertex position list
    const Eigen::MatrixXd & V;
    // Pointer to mesh indices list
    const Eigen::MatrixXi & F;
    // face index
    int f;
    // Pointer to per-corner texture coordinate data
    const Eigen::MatrixXd * TC;
    // Pointer to per-face texture coordinate indices
    const Eigen::MatrixXi * FTC;
    // Material index for this face
    int material_id;
    // Pointer to the character material table
    const std::vector<MeshMaterial> * materials;
    // Pointer to the loaded texture table
    const std::vector<Texture> * textures;
    // Record with vertex and face set this MeshTriangle references _and_
    // compute bounding box for this triangle.
    //
    // Inputs:
    //   V  pointer to mesh vertex list
    //   F  pointer to mesh face list
    //   f  index of triangle in _F
    // Side effects: inserts this triangle into .box (see Object.h)
    inline MeshTriangle(
      const Eigen::MatrixXd & V,
      const Eigen::MatrixXi & F,
      const int f);
    inline MeshTriangle(const Eigen::MatrixXd & V, const Eigen::MatrixXi & F, const Eigen::MatrixXd & TC, const Eigen::MatrixXi & FTC, const Eigen::VectorXi & face_material, const std::vector<MeshMaterial> & materials, const std::vector<Texture> & textures, const int f);

    inline void refit_box();
};


// Implementation

#include "insert_triangle_into_box.h"

inline MeshTriangle::MeshTriangle(
    const Eigen::MatrixXd & _V,
    const Eigen::MatrixXi & _F,
    const int _f): aabb_node(), V(_V), F(_F), f(_f), TC(0), FTC(0), material_id(-1), materials(0), textures(0)
{
  insert_triangle_into_box(
    V.row(F(f,0)),
    V.row(F(f,1)),
    V.row(F(f,2)),
    box);
}

inline MeshTriangle::MeshTriangle(const Eigen::MatrixXd & _V, const Eigen::MatrixXi & _F, const Eigen::MatrixXd & _TC, const Eigen::MatrixXi & _FTC, const Eigen::VectorXi & _face_material, const std::vector<MeshMaterial> & _materials, const std::vector<Texture> & _textures, const int _f): aabb_node(), V(_V), F(_F), f(_f), TC(&_TC), FTC(&_FTC), material_id(_face_material(_f)), materials(&_materials), textures(&_textures)
{
  refit_box();
}

inline void MeshTriangle::refit_box()
{
  // Recompute this triangle's bounding box from its current vertex positions.
  box = BoundingBox();
  insert_triangle_into_box(V.row(F(f,0)), V.row(F(f,1)), V.row(F(f,2)), box);
}

#endif
