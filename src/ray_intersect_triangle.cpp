#include "ray_intersect_triangle.h"
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/QR>

/* Tolerance for determining a zero value */
constexpr double EPSILON = 1e-6;

/*
* Returns true if abs(`val`) < EPSILON (i.e. val is zero).
*/
static bool is_zero(double val) {
    return std::abs(val) < EPSILON;
}


bool ray_intersect_triangle(
  const Ray & ray,
  const Eigen::RowVector3d & A,
  const Eigen::RowVector3d & B,
  const Eigen::RowVector3d & C,
  const double min_t,
  const double max_t,
  double & t)
{
    /*
    * p0 = A = the first corner of the triangle (p0 in the textbook)
    * v1 = B - A = side 1 of the triangle. Note v1 is in the plane of the triangle
    * v2 = C - A = side 2 of the triangle, also contained in the plane of the triangle
    */
   const Eigen::RowVector3d p = A;
   const Eigen::RowVector3d v1 = B - A;
   const Eigen::RowVector3d v2 = C - A;

   /* Note eye and dir are COLUMN VECTORS */
   const Eigen::Vector3d eye = ray.origin;
   const Eigen::Vector3d dir = ray.direction;
    
    /* TODO: develop robust numerical equality/math comparison tools */
    /*
    * If the ray's direction is normal to the triangle's normal vector,
    * no intersection occurs (ray and plane are parallel). 
    */
    const Eigen::RowVector3d cross = v1.cross(v2); /* v1 and v2 are row vectors, so we get a row vector */
    if (is_zero(cross.transpose().dot(dir))) {
        return false;
    }

    /*
    * Solve the system Ax = b.
    *
    * A will be the cofficient matrix, and b will be the constants column vector.
    * 
    * A's first column is eye - scene, which equals -1 * dir.
    * A's second and third columns are v1 and v2, respectively.
    *
    * b equals eye - p.
    *
    * The solution vector will be (t, alpha, beta).
    */
    Eigen::Matrix3d M;
    M << -1 * dir(0), v1(0), v2(0),
         -1 * dir(1), v1(1), v2(1),
         -1 * dir(2), v1(2), v2(2); 

    /* p is a row vector */
    const Eigen::Vector3d b = eye - p.transpose();
    const Eigen::Vector3d x = M.colPivHouseholderQr().solve(b);

    const double t_tmp = x(0), alpha = x(1), beta = x(2);

    /* TODO: improve comparisons for numerical robustness! */
    if (alpha < 0 - EPSILON || beta < 0 - EPSILON || alpha + beta > 1 + EPSILON || t_tmp < min_t - EPSILON || t_tmp > max_t + EPSILON) {
        return false;
    }

    t = t_tmp;

    return true;
}

