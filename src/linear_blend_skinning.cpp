#include "linear_blend_skinning.h"


/*
* Linear blend skinning performs a weighted transformation on each vertex.
* Let v-hat_j be the rest position of the j-th vertex. The position of the j-th vertex is then
*
* For all bones i through n, v_j += weight of i-th bone on j-th vertex * deformation transform of i-th bone * v-hat_j
*/
void linear_blend_skinning(
  const Eigen::MatrixXd & V,
  const Skeleton & skeleton,
  const std::vector<Eigen::Affine3d,Eigen::aligned_allocator<Eigen::Affine3d> > & T,
  const Eigen::MatrixXd & W,
  Eigen::MatrixXd & U)
{
    U.resize(V.rows(), 3);

    for (Eigen::Index j = 0; j < V.rows(); j++) 
    {
        Eigen::Vector3d u = Eigen::Vector3d::Zero(); 
        Eigen::Vector3d v = V.row(j).transpose();

        for (int i = 0; i < static_cast<int>(skeleton.size()); i++)
        {
            /* -1 means no associated weight, so this bone doesn't contribute anything */
            if (skeleton[i].weight_index == -1) {
                continue;
            }
            u += W(j, skeleton[i].weight_index) * (T[i] * v); 
        }

        U.row(j) = u.transpose();
    }
}
