#ifndef AABBTREE_H
#define AABBTREE_H

#include "BoundingBox.h"
#include "Object.h"
#include <Eigen/Core>
#include <memory>
#include <vector>

// Implementation
#include "ray_intersect_box.h"

struct aabb_node 
{
  // Pointers to left and right subtree branches. These could be another
  // AABBTree (internal node) or a leaf (primitive Object like MeshTriangle, or
  // CloudPoint)
  std::shared_ptr<aabb_node> left;
  std::shared_ptr<aabb_node> right;

  BoundingBox box;

  // Construct an empty node. MeshTriangle uses this constructor for its base.
  aabb_node() = default;

  // Construct a axis-aligned bounding box tree given a list of objects. Use the
  // midpoint along the longest axis of the box containing the given objects to
  // determine the left-right split.
  //
  // Inputs:
  //   objects  list of objects to store in this AABBTree
  //   Optional inputs:
  //     depth  depth of this tree (usually set by constructor of parent as
  //       their depth+1)
  // Side effects: num_leaves is set to objects.size() and left/right pointers
  // set to subtrees or leaf Objects accordingly.
  aabb_node(const std::vector<std::shared_ptr<aabb_node> > & triangles);

  // Object implementations (see Object.h for API)
  bool ray_intersect(
    const Ray& ray,
    const double min_t,
    const double max_t,
    double & t,
    std::shared_ptr<Object> & descendant) const;
};

void refit_aabb_tree(const std::shared_ptr<aabb_node> & tree);

#endif
