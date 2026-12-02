#include <Eigen/Core>

constexpr double EPSILON = 0.0000001;

Eigen::Vector3d reflect(const Eigen::Vector3d & in, const Eigen::Vector3d & n)
{
    /* Should technically already be normalized, but just in case */
    const Eigen::Vector3d unit_in = in.normalized();
    const Eigen::Vector3d unit_n = n.normalized();

    /* From the textbook. Should be the same formula from the class slides */
    return unit_in - 2 * (unit_in.dot(unit_n)) * unit_n;
}
