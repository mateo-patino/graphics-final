#include "insert_box_into_box.h"
#include <algorithm>

/*
* We want to grow B's dimensions so as to contain all of B and A
* To do this, we'll modify the min corner of B to be the smallest
* coordinates along each axis and the max corner to be the largest
* coordinate.
*/
void insert_box_into_box(
  const BoundingBox & A,
  BoundingBox & B)
{
    for (int i = 0; i < 3; i++) {
        B.min_corner(i) = std::min(A.min_corner(i), B.min_corner(i));
        B.max_corner(i) = std::max(A.max_corner(i), B.max_corner(i));
    }
}

