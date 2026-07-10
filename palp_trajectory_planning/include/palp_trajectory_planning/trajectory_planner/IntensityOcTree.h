//
// Created by fisc_m7 on 12/11/23.
//

#pragma once

// std
#include <iostream>

// OctoMap
#include <octomap/OcTreeNode.h>
#include <octomap/OccupancyOcTreeBase.h>

namespace palp_trajectory_planning {
namespace trajectory_planner {

// forward declartion for "friend"
class IntensityOcTree;

class IntensityOcTreeNode : public octomap::OcTreeNode {
public:
    friend class IntensityOcTree; // needs access to node children (inherited)

public:
    IntensityOcTreeNode() : OcTreeNode(), intensity_(0) {}

    IntensityOcTreeNode(const IntensityOcTreeNode& rhs) = default;

    bool operator==(const IntensityOcTreeNode& rhs) const{
        return (rhs.value == value && rhs.intensity_ == intensity_);
    }

    float intensity_;
};

//! See ColorOcTree.h in Ocotomaps include
class IntensityOcTree : public octomap::OccupancyOcTreeBase<IntensityOcTreeNode> {
public:
    explicit IntensityOcTree(const double& resolution) : OccupancyOcTreeBase(resolution) {};

    IntensityOcTree* create() const override { return new IntensityOcTree(resolution); }
};

}  // namespace trajectory_planner
}  // namespace palp_trajectory_planning
