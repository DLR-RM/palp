# Generic set of parameters to use with base local planners
# To use:
#
#  from dwa_planner import add_dwa_planner_params
#  gen = ParameterGenerator()
#  add_dwa_planner_params(gen)
#  ...
#

def add_dwa_planner_params(gen):
    gen.add("trajectory_generation_frequency", description="Frequency at which the trajectory generation is run."
                                                           "Only configurable between action service calls.",
            paramtype="double", default=20, min=0.01, configurable=True)
    gen.add("continued_acceleration",
            description="whether velocity of trajectory changes over time (roll out) or not (DWA)",
            paramtype="bool", default=False, configurable=True)

    gen.add("vx_samples", description="The number of samples to use when exploring the x velocity space",
            paramtype="int", default=5, min=1, configurable=True)
    gen.add("vy_samples", description="The number of samples to use when exploring the y velocity space",
            paramtype="int", default=1, min=1, configurable=True)
    gen.add("vth_samples", description="The number of samples to use when exploring the theta velocity space",
            paramtype="int", default=10, min=1, configurable=True)

    gen.add("sim_time", description="The amount of time to roll trajectories out for in seconds",
            paramtype="double", default=1.7, min=0.0, configurable=True)
    gen.add("sim_granularity",
            description="The time granularity with which to check for collisions along each trajectory",
            paramtype="double", default=0.025, min=0.0, configurable=True)
    gen.add("angular_sim_granularity",
            description="The time granularity with which to check for collisions for rotations",
            paramtype="double", default=0.1, min=0.0, configurable=True)

    gen.add("goal_distance_bias", description="The weight for the goal distance part of the cost function",
        paramtype="double", default=0.8, min=0.0, configurable=True)
    gen.add("goal_progress_distance_critic", description="Cost for goal progress within this distance is enlarged.",
            paramtype="double", default=5.0, min=0.0, configurable=True)
    gen.add("goal_progress_k", description="Exponent for goal progress scaling.",
            paramtype="double", default=0.0, min=0.0, configurable=True)

    gen.add("path_distance_bias", description="The weight for the path distance part of the cost function",
            paramtype="double", default=0.6, min=0.0, configurable=True)

    gen.add("obstacle_distance_bias", description="The weight for the obstacle distance part of the cost function",
            paramtype="double", default=0.1, min=0.0, configurable=True)
    gen.add("obstacle_barrier_distance", description="Continuously maps values in the costmap with distance below this to inf,"
                                                     "at this to 1 and above this to 0. "
                                                     "We assume that the costmap encodes cost 1 / (1 + obst_dist).",
            paramtype="double", default=2.0, min=0.0, configurable=True)
    gen.add("obstacle_distance_k", description="Exponent for obstacle cost decay.",
            paramtype="double", default=2.0, min=0.0, configurable=True)

    gen.add("twirling_bias", description="The weight for penalizing any changes in robot heading",
            paramtype="double", default=0.0, min=0.0, configurable=True)


    gen.add("oscillation_bias", description="Set to 0 to disable this cost function.",
            paramtype="double", default=0.0, min=0.0, configurable=True)
    gen.add("stop_time_buffer", description="The amount of time that the robot must stop before a collision in order for a"
                                            "trajectory to be considered valid in seconds",
            paramtype="double", default=0.2, min=0.0, configurable=True)
    gen.add("oscillation_reset_dist", description="The distance the robot must travel before oscillation flags are reset,"
                                                  "in meters",
            paramtype="double", default=0.05, min=0.0, configurable=True)
    gen.add("oscillation_reset_angle", description="The angle the robot must turn before oscillation flags are reset, in radians",
            paramtype="double", default=0.2, min=0.0, configurable=True)

    gen.add("goal_front_distance_bias", description="The weight for the nose goal alignment part of the cost function",
            paramtype="double", default=0.0, min=0.0, configurable=True)
    gen.add("alignment_bias", description="The weight for the nose path alignment part of the cost function",
            paramtype="double", default=0.0, min=0.0, configurable=True)
    gen.add("forward_point_distance", description="The distance from the center point of the robot to place an additional"
                                                  "scoring point, in meters",
            paramtype="double", default=0.325, configurable=True)

    gen.add("scaling_speed", description="The absolute value of the velocity at which to start scaling the robots footprint, in m/s",
            paramtype="double", default=0.25, min=0.0, configurable=True)
    gen.add("max_scaling_factor", description="The maximum factor to scale the robots footprint by",
            paramtype="double", default=0.2, min=0.0, configurable=True)

    gen.add("sum_scores", description="",
            paramtype="bool", default=False, configurable=True)
    gen.add("cheat_factor", description="",
            paramtype="double", default=1.0, configurable=True)

    gen.add("prune_plan", description="Start following closest point of global plan, not first point (if different).",
            paramtype="bool", default=False, configurable=True)
