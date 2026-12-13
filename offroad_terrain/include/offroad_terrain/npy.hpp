// Reading a 2D array from a NumPy .npy file, for the DEM's heights.npy.
#pragma once

#include <string>

#include <Eigen/Core>

namespace offroad_terrain
{

// The array in path: format 1.0 to 3.0, little-endian float32 or float64, two
// dimensions, C or Fortran order. Throws std::runtime_error on anything else.
Eigen::MatrixXd loadNpy(const std::string & path);

}  // namespace offroad_terrain
