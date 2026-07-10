/*********************************************************************
*
* Software License Agreement (BSD License)
*
*  Copyright (c) 2009, Willow Garage, Inc.
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of Willow Garage, Inc. nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*
* Author: Eitan Marder-Eppstein
*********************************************************************/
#ifndef DWA_LOCAL_PLANNER_VELOCITY_ITERATOR_H_
#define DWA_LOCAL_PLANNER_VELOCITY_ITERATOR_H_

#include <algorithm>
#include <cmath>
#include <vector>

namespace palp_trajectory_planning {
namespace trajectory_planner {

/**
* Get even sized samples between min and max
*/
class VelocityIterator {
public:
  VelocityIterator(const double& min, const double& max, const unsigned int& num_samples,
                   const bool& insert_zero_velocity_sample=false) :
  current_index_{0}
  {
    if (min == max) {
      samples_.push_back(min);
      return;
    }

    const unsigned int num_samples_positive = std::max(1, static_cast<int>(num_samples));
    if (num_samples_positive == 1) {
        samples_.push_back((max - min) / 2);
        return;
    }

    // e.g. for 4 samples, split distance in 3 evenly spaced parts
    double step_size = (max - min) / double(num_samples_positive - 1);
    for (unsigned int i = 0; i < num_samples_positive; ++i) {
        double current_sample = min + step_size * i;

        if (insert_zero_velocity_sample && i > 0) {
            if (samples_[i] < 0.0 && current_sample > 0.0) {
                samples_.push_back(0.0);
            }
        }

        samples_.push_back(current_sample);
    }
  }

  double getVelocity(){
    return samples_.at(current_index_);
  }

  VelocityIterator& operator++(int){
    current_index_++;
    return *this;
  }

  void reset(){
      current_index_ = 0;
  }

  bool isFinished(){
    return current_index_ >= samples_.size();
  }

private:
  std::vector<double> samples_;
  unsigned int current_index_;
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning

#endif
