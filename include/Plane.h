#ifndef PLANE_H
#define PLANE_H

#include <memory>
#include <Eigen/Core>
#include "Ray.h"
#include "Material.h"

class Plane
{
  public:
    // Point on plane
    Eigen::Vector3d point;
    // Normal of plane
    Eigen::Vector3d normal;

    /* Note we've made this a pointer */
    std::shared_ptr<Material> material; 

  // Intersect plane with ray.
  //
  // Inputs:
  //   Ray  ray to intersect with
  //   min_t  minimum parametric distance to consider
  // Outputs:
  //   t  first intersection at ray.origin + t * ray.direction
  //   n  surface normal at point of intersection
  // Returns iff there a first intersection is found.
  bool intersect(
    const Ray & ray, const double min_t, double & t, Eigen::Vector3d & n) const;
};

#endif
