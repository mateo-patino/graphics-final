#ifndef BARYCENTRIC_COORDINATES_H
#define BARYCENTRIC_COORDINATES_H

#include <Eigen/Core>

Eigen::Vector3d barycentric_coordinates(const Eigen::Vector3d & p, const Eigen::RowVector3d & A, const Eigen::RowVector3d & B, const Eigen::RowVector3d & C);

#endif
