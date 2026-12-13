// Unit tests for reading .npy files (npy.hpp).
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "offroad_terrain/npy.hpp"

using offroad_terrain::loadNpy;

namespace
{

// A version 1.0 .npy file with that header dictionary and raw data.
std::string write(const std::string & name, const std::string & dict, const std::string & data)
{
  const std::string path = std::string(::testing::TempDir()) + name;
  std::string header = dict;
  // Magic (6) + version (2) + length (2) + header, padded with spaces to 64 bytes, '\n'.
  const size_t total = 10 + header.size() + 1;
  header += std::string((64 - total % 64) % 64, ' ') + "\n";
  std::ofstream out(path, std::ios::binary);
  out.write("\x93NUMPY\x01\x00", 8);
  const auto length = static_cast<uint16_t>(header.size());
  out.put(static_cast<char>(length & 0xff));
  out.put(static_cast<char>(length >> 8));
  out << header << data;
  return path;
}

template<typename T>
std::string bytes(const std::vector<T> & values)
{
  return std::string(reinterpret_cast<const char *>(values.data()), values.size() * sizeof(T));
}

}  // namespace

TEST(LoadNpy, Float32InRowOrder)
{
  const auto path = write(
    "f4.npy", "{'descr': '<f4', 'fortran_order': False, 'shape': (2, 3), }",
    bytes(std::vector<float>{1, 2, 3, 4, 5, 6}));
  const Eigen::MatrixXd m = loadNpy(path);
  ASSERT_EQ(m.rows(), 2);
  ASSERT_EQ(m.cols(), 3);
  EXPECT_DOUBLE_EQ(m(0, 2), 3.0);
  EXPECT_DOUBLE_EQ(m(1, 0), 4.0);
}

TEST(LoadNpy, Float64InColumnOrder)
{
  const auto path = write(
    "f8.npy", "{'descr': '<f8', 'fortran_order': True, 'shape': (2, 3), }",
    bytes(std::vector<double>{1.5, 4.5, 2.5, 5.5, 3.5, 6.5}));
  const Eigen::MatrixXd m = loadNpy(path);
  EXPECT_DOUBLE_EQ(m(0, 1), 2.5);
  EXPECT_DOUBLE_EQ(m(1, 2), 6.5);
}

TEST(LoadNpy, RefusesWhatItCannotRead)
{
  EXPECT_THROW(loadNpy(std::string(::testing::TempDir()) + "missing.npy"), std::runtime_error);
  EXPECT_THROW(
    loadNpy(write("i4.npy", "{'descr': '<i4', 'fortran_order': False, 'shape': (1, 1), }",
      bytes(std::vector<int>{1}))), std::runtime_error);
  EXPECT_THROW(
    loadNpy(write("1d.npy", "{'descr': '<f8', 'fortran_order': False, 'shape': (2,), }",
      bytes(std::vector<double>{1, 2}))), std::runtime_error);
  EXPECT_THROW(
    loadNpy(write("short.npy", "{'descr': '<f8', 'fortran_order': False, 'shape': (2, 2), }",
      bytes(std::vector<double>{1, 2}))), std::runtime_error);
}
