#include "euler_angles_to_transform.h"
#include <cmath>


/*
* Returns the 3x3 rotation matrix given an angle `theta` and an axis `ax`.
* `ax` = 0 returns a rotation around the x axis. Otherwise, a rotation about
* the z axis is returned. (Below we just need rotations around x and z, so careful
* if you need a rotation about y! This function does not support it!)
*/
static Eigen::Matrix3d get_rotation_matrix(double theta, int ax)
{
    constexpr double PI = 3.14159265358979323846;
    double sin = std::sin(2 * PI * (theta / 360));
    double cos = std::cos(2 * PI * (theta / 360));

    Eigen::Matrix3d out;

    /* Rotation about x */
    if (ax == 0) 
    {
        out << 1, 0, 0,
               0, cos, -1*sin,
               0, sin, cos; 
    }
    else 
    {
        out << cos, -1*sin, 0,
               sin, cos, 0,
               0, 0, 1;
    }

    return out;
}


Eigen::Affine3d euler_angles_to_transform(
  const Eigen::Vector3d & xzx)
{
    /*
    * Eigen::Affine3d transformations are rigid body transformations in 3-space in homogeneous coordinates.
    * Hence, the rightmost column in matrix A represents a translation and the 3 leftmost
    * columns represent rotations. The bottom row is zero except for the 4th entry, which
    * should be 1.
    *
    * This transformation we build here has no translational component, so we leave that as zero
    * and embed the rotation matrix in the upper-left part.
    */

    /* 
    * Build 3x3 rotation matrix by multiplying rotating around x, then z, then x again 
    * The final rotation matrix is the product of each individual rotation.
    */
    const Eigen::Matrix3d xrot1 = get_rotation_matrix(xzx(0), 0);
    const Eigen::Matrix3d zrot = get_rotation_matrix(xzx(1), 1);
    const Eigen::Matrix3d xrot2 = get_rotation_matrix(xzx(2), 0);

    const Eigen::Matrix3d rot = xrot2 * zrot * xrot1; 

    Eigen::Affine3d A;

    A.matrix() << 
    rot(0,0), rot(0, 1), rot(0, 2), 0,
    rot(1,0), rot(1, 1), rot(1, 2), 0,
    rot(2,0), rot(2, 1), rot(2, 2), 0,
    0,0,0,1;

    return A;
}
