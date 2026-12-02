#ifndef MESH_TRIANGLE_H
#define MESH_TRIANGLE_H

#include "Object.h"
#include "AABBTree.h"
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
};


// Implementation

#include "insert_triangle_into_box.h"

inline MeshTriangle::MeshTriangle(
    const Eigen::MatrixXd & _V,
    const Eigen::MatrixXi & _F,
    const int _f): aabb_node(), V(_V), F(_F), f(_f)
{
  insert_triangle_into_box(
    V.row(F(f,0)),
    V.row(F(f,1)),
    V.row(F(f,2)),
    box);
}

#endif
