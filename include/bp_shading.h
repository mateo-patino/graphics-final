#ifndef BP_SHADING
#define BP_SHADING

#include "Ray.h"
#include "Plane.h"
#include "AABBTree.h"
#include "Light.h"
#include "Object.h"
#include <Eigen/Core>
#include <vector>
#include <memory>

// Given a ray and its hit in the scene, return the Blinn-Phong shading
// contribution over all _visible_ light sources (e.g., take into account
// shadows). Use a hard-coded value of ia=0.1 for ambient light.
// 
// Inputs:
//   ray  incoming ray
//   plane pointer to Plane
//   t  _parametric_ distance along ray to hit
//   n  unit surface normal at hit
//   objects  list of objects in the scene
//   lights  list of lights in the scene
// Returns shaded color collected by this ray as rgb 3-vector
Eigen::Vector3d blinn_phong_shading_on_plane(
  const Ray & ray,
  std::shared_ptr<Plane> plane,
  const double & t,
  const Eigen::Vector3d & n,
  const std::vector< std::shared_ptr<Object> > & objects,
  const std::vector<std::shared_ptr<Light> > & lights);

// Given a ray and its hit in the scene, return the Blinn-Phong shading
// contribution over all _visible_ light sources (e.g., take into account
// shadows). Use the material and texture attached to the hit triangle.
//
// Inputs:
//   ray  incoming ray
//   descendant pointer to the hit MeshTriangle
//   t  _parametric_ distance along ray to hit
//   n  unit surface normal at hit
//   objects  list of objects in the scene
//   lights  list of lights in the scene
// Returns shaded color collected by this ray as rgb 3-vector
Eigen::Vector3d blinn_phong_shading_on_mesh(
  const Ray & ray,
  std::shared_ptr<aabb_node> descendant,
  const double & t,
  const Eigen::Vector3d & n,
  const std::vector< std::shared_ptr<Object> > & objects,
  const std::vector<std::shared_ptr<Light> > & lights);

#endif
