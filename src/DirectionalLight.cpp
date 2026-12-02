#include "DirectionalLight.h"
#include <limits>


/*
* this->d is the constant direction of the source light.
*
* The d parameter is the direction of the source light from the query point q
* toward the source light, so it's simply this->d flipped around.
*/
void DirectionalLight::direction(const Eigen::Vector3d & q, Eigen::Vector3d & d, double & max_t) const
{
    (void) q;

    d = -1 * this->d.normalized();

    /* Directional lights are infinitely far away by definition */
    max_t = std::numeric_limits<double>::infinity();
}

