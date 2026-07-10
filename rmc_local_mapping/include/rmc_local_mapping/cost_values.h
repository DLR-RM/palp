/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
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
#pragma once

#include <limits>
#include <cmath>

/** Provides a mapping for often used cost values */
namespace rmc_local_mapping {

    typedef float COSTTYPE;

    // ROS1 melodic defines this as an encapsulated class,
    // which is generally good.
    // A flattened definition is used here to fit it into
    // the LRU planner.
    typedef COSTTYPE* Costmap2D;

    static const COSTTYPE NO_INFORMATION = std::numeric_limits<COSTTYPE>::quiet_NaN();
    static const COSTTYPE LETHAL_OBSTACLE = std::numeric_limits<COSTTYPE>::infinity();
    static const COSTTYPE INSCRIBED_INFLATED_OBSTACLE = std::numeric_limits<COSTTYPE>::infinity();

    inline bool isValueEqualToNoInformation(const COSTTYPE& value) {
        return std::isnan(value);
    }

    inline bool isValueEqualToLethalObstacle(const COSTTYPE& value) {
        return std::isinf(value);
    }

    inline bool isValueEqualToInscribedInflatedObstacle(const COSTTYPE& value) {
        return std::isinf(value);
    }

} // namespace rmc_local_mapping
