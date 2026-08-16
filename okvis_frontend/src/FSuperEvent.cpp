/**
 * @file FSuperEvent.cpp
 * @brief Header file for the Frontend class.
 *
 * License: BSD, see https://github.com/dorian3d/DBoW2/blob/master/LICENSE.txt
 * @author Dorian Galvez-Lopez
 * @author Stefan Leutenegger
 *
 */

#include <vector>
#include <string>
#include <sstream>
#include <cmath>

#include <DBoW2/FSuperEvent.hpp>

#include <iostream>

#ifdef OKVIS_HAVE_SUPEREVENT
#include <superevent/superevent_util_inl.hpp>
#endif

using namespace std;

namespace DBoW2 {

// --------------------------------------------------------------------------

void FSuperEvent::meanValue(const std::vector<FSuperEvent::pDescriptor> &descriptors,
  FSuperEvent::TDescriptor &mean)
{
  mean.resize(0);

  if (descriptors.empty()) {
    return;
  }

  mean.resize(L, false);
  std::fill(mean.begin(), mean.end(), 0);

  double N = static_cast<double>(descriptors.size());

  // Add all
  std::array<double, L> meanDouble{};
  for (const auto& desc : descriptors) {
    for (int i = 0; i < L; ++i) {
      meanDouble[i] += static_cast<double>(desc->at(i));
    }
  }

  // Divide
  double squaredNorm = 0;
  for (int i=0; i<L; ++i) {
    meanDouble[i] /= N;
    squaredNorm += meanDouble[i] * meanDouble[i];
  }
  double rescaleFactor = superevent::SuperEvent::kDescriptorQuantizationScalingFactor_ / sqrt(squaredNorm);

  // Rescale to quantized unit length
  double clampVal = static_cast<double>(superevent::SuperEvent::kMaxDescriptorValueRange_);
  for (int i=0; i<L; ++i) {
    meanDouble[i] *= rescaleFactor;
    if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
      meanDouble[i] = round(meanDouble[i]);
      meanDouble[i] = std::clamp(meanDouble[i], -clampVal, clampVal);
    }
    mean[i] = static_cast<superevent::SuperEvent::DescriptorDataType_>(meanDouble[i]);
  }
}

// --------------------------------------------------------------------------

double FSuperEvent::distance(const FSuperEvent::TDescriptor &a, const FSuperEvent::TDescriptor &b)
{
  double dist = superevent::cos_distance(&a[0], &b[0]);
  if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
    // DBow needs distance of 0 for same descriptor, but we have rounding errors
    dist = dist < 0.1 ? 0.0 : dist;
  }
  return dist;
}

// --------------------------------------------------------------------------

std::string FSuperEvent::toString(const FSuperEvent::TDescriptor &a)
{
  stringstream ss;
  for(size_t i = 0; i < L; ++i)
  {
    if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
      ss << static_cast<int>(a[i]) << " ";
    } else {
      ss << static_cast<float>(a[i]) << " ";
    }
  }
  return ss.str();
}

// --------------------------------------------------------------------------

void FSuperEvent::fromString(FSuperEvent::TDescriptor &a, const std::string &s)
{
  stringstream ss(s);
  std::string temp;
  for(size_t i = 0; i < L; ++i)
  {
    std::getline(ss, temp, ' ');
    if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
      a.push_back(std::stoi(temp));
    } else {
      a.push_back(std::stof(temp));
    }
  }
}

// --------------------------------------------------------------------------

void FSuperEvent::toMat32F(const std::vector<TDescriptor> &descriptors,
    cv::Mat &mat)
{
  if(descriptors.empty())
  {
    mat.release();
    return;
  }

  const int N = static_cast<int>(descriptors.size());
  mat.create(N, L, CV_32FC1);

  for (int i = 0; i < N; ++i) {
    float* rowPtr = mat.ptr<float>(i);
    for (int j = 0; j < L; ++j) {
      rowPtr[j] = static_cast<float>(descriptors[i][j]);
    }
  }
}

// --------------------------------------------------------------------------

} // namespace DBoW2
