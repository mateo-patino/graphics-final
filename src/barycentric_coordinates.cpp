#include "barycentric_coordinates.h"
#include <cmath>

Eigen::Vector3d barycentric_coordinates(const Eigen::Vector3d & p, const Eigen::RowVector3d & A, const Eigen::RowVector3d & B, const Eigen::RowVector3d & C)
{
    // Convert the triangle corners into column vectors.
    Eigen::Vector3d a = A.transpose();
    Eigen::Vector3d b = B.transpose();
    Eigen::Vector3d c = C.transpose();

    // Compute the two triangle edge vectors and the vector to the query point.
    Eigen::Vector3d v0 = b - a;
    Eigen::Vector3d v1 = c - a;
    Eigen::Vector3d v2 = p - a;

    // Compute the dot products used by the barycentric-coordinate formula.
    double d00 = v0.dot(v0);
    double d01 = v0.dot(v1);
    double d11 = v1.dot(v1);
    double d20 = v2.dot(v0);
    double d21 = v2.dot(v1);

    // Compute the denominator of the barycentric-coordinate formula.
    double denominator = d00 * d11 - d01 * d01;

    // Return zero weights for a degenerate triangle.
    if (std::abs(denominator) < 1e-12) return Eigen::Vector3d::Zero();

    // Compute the weights for the three triangle corners.
    double w1 = (d11 * d20 - d01 * d21) / denominator;
    double w2 = (d00 * d21 - d01 * d20) / denominator;
    double w0 = 1.0 - w1 - w2;

    return Eigen::Vector3d(w0, w1, w2);
}
