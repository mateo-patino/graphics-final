#include "PointLight.h"

/*
* PointLight objects have a p attribute representing their position
* in space. This function computes the UNIT (UNIT!!) vector from a query
* point q to a source point light located at p.
*
* 
*/
void PointLight::direction(const Eigen::Vector3d & q, Eigen::Vector3d & d, double & max_t) const 
{
    Eigen::Vector3d p_minus_q = p - q;
    d = p_minus_q.normalized();    

    /*
    * Since d is a unit vector, we must go a parametric distance of norm(p - q)
    * from q to get to p. Since t is (assumed to be) the parameter in the ray q + td
    * and d is a unit vector, the parametric distance is the same as the physical distance.
    *
    * This can be show by solving q + td = p for t by hand.
    */
    max_t = p_minus_q.norm();
}
