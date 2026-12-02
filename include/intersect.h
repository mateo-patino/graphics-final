#ifndef INTERSECT_H
#define INTERSECT_H

#include "Ray.h"
#include "Plane.h"
#include "AABBTree.h"
#include <Eigen/Core>
#include <memory>

/* This script contains intersection test functions */

/* Ray-Plane intersection test */
bool ray_intersect_plane(const Ray& ray, const Plane& plane, const double min_t, double& t, Eigen::Vector3d& n);

/* Ray-AABBTree intersecion test */
bool ray_intersect_aabb(const Ray& ray, const std::shared_ptr<aabb_node> tree, const double min_t, const double max_t, double& t,
                        std::shared_ptr<aabb_node>& descendant, Eigen::Vector3d& normal);

#endif

