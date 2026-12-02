#ifndef OBJECT_H
#define OBJECT_H

// Empty "boxable" and hierarchical object class
#include "BoundingBox.h"
#include <Eigen/Core>
#include <memory>

/* Forward declaration */
struct Ray;

enum object_type {
    PLANE,
    AABBTREE
}; 

struct Object {
    object_type obj_type;
    std::shared_ptr<void> obj;
};


struct OldObject
{
  /* This box member is initialized to an empty box whenever an Object is instantiated */
  BoundingBox box;
  // Intersect this object with a ray
  //
  // Inputs:
  //   ray  ray being shot
  //   min_t  minimum parametric distance along ray to consider 
  //   max_t  maximum parametric distance along ray to consider 
  // Object:
  //   t  parameteric distance of hit along ray
  //   descendant  if the hit was found at a descendant, pass along a pointer to
  //     that descendant (only necessary for hierarchical Objects)
  // Returns true iff a valid hit was recorded
  virtual bool ray_intersect(
    const Ray& ray,
    const double min_t,
    const double max_t,
    double & t,
    std::shared_ptr<Object> & descendant) const = 0;
};

#endif
