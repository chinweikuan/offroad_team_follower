#include "offroad_terrain/npy.hpp"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <regex>
#include <stdexcept>
#include <vector>

namespace offroad_terrain
{

namespace
{

template<typename T>
Eigen::MatrixXd readValues(std::ifstream & in, Eigen::Index rows, Eigen::Index cols, bool fortran)
{
  std::vector<T> values(static_cast<size_t>(rows * cols));
  in.read(reinterpret_cast<char *>(values.data()),
    static_cast<std::streamsize>(values.size() * sizeof(T)));
  if (!in) {
    throw std::runtime_error("npy: file shorter than its shape");
  }
  Eigen::MatrixXd out(rows, cols);
  for (Eigen::Index r = 0; r < rows; ++r) {
    for (Eigen::Index c = 0; c < cols; ++c) {
      out(r, c) = static_cast<double>(values[static_cast<size_t>(
          fortran ? c * rows + r : r * cols + c)]);
    }
  }
  return out;
}

}  // namespace

Eigen::MatrixXd loadNpy(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("npy: cannot open " + path);
  }
  char magic[8];
  in.read(magic, 8);
  if (!in || std::memcmp(magic, "\x93NUMPY", 6) != 0) {
    throw std::runtime_error("npy: not a .npy file: " + path);
  }
  const int major = static_cast<unsigned char>(magic[6]);
  uint32_t header_length = 0;
  if (major == 1) {
    unsigned char b[2];
    in.read(reinterpret_cast<char *>(b), 2);
    header_length = b[0] | (b[1] << 8);
  } else if (major == 2 || major == 3) {
    unsigned char b[4];
    in.read(reinterpret_cast<char *>(b), 4);
    header_length = b[0] | (b[1] << 8) | (b[2] << 16) | (static_cast<uint32_t>(b[3]) << 24);
  } else {
    throw std::runtime_error("npy: unknown format version in " + path);
  }
  std::string header(header_length, '\0');
  in.read(header.data(), header_length);
  if (!in) {
    throw std::runtime_error("npy: truncated header in " + path);
  }

  std::smatch m;
  if (!std::regex_search(header, m, std::regex("'descr':\\s*'([^']*)'"))) {
    throw std::runtime_error("npy: no descr in " + path);
  }
  const std::string descr = m[1];
  const bool fortran = header.find("'fortran_order': True") != std::string::npos;
  if (!std::regex_search(header, m, std::regex("'shape':\\s*\\((\\d+),\\s*(\\d+),?\\s*\\)"))) {
    throw std::runtime_error("npy: " + path + " is not two-dimensional");
  }
  const Eigen::Index rows = std::stol(m[1]);
  const Eigen::Index cols = std::stol(m[2]);
  if (descr == "<f4") {
    return readValues<float>(in, rows, cols, fortran);
  }
  if (descr == "<f8") {
    return readValues<double>(in, rows, cols, fortran);
  }
  throw std::runtime_error("npy: " + path + " holds " + descr + ", not float32 or float64");
}

}  // namespace offroad_terrain
