# Generic set of parameters to use with base local planners
# To use:
#
#  from pan_tilt import add_pan_tilt_params
#  gen = ParameterGenerator()
#  add_pan_tilt_params(gen)
#  ...
#

def add_pan_tilt_params(gen):
    gen.add("pan_default", description="Default pan angle in rad. Used if not tracking the next pose. Typically set to 0.",
            paramtype="double", default=0, min=0.0, max=3.14, configurable=True)
    gen.add("pan_max", description="Maximum pan angle in rad into positive and negative direction.",
            paramtype="double", default=1.57, min=0.0, max=3.14, configurable=True)
    gen.add("max_vel_pan", description="The absolute value of the maximum rotational velocity for pan in rad/s",
            paramtype="double", default= 1.0, min=0.0, configurable=True)
    gen.add("acc_lim_pan", description="The acceleration limit in the pan direction",
            paramtype="double", default=1.0, min=0.0, configurable=True)

    gen.add("tilt_default", description="Default tilt angle in rad. Used when not tracking the next pose.",
            paramtype="double", default=0.33, min=0.0, max=3.14, configurable=True)
    gen.add("tilt_min", description="Minimum tilt angle in rad.",
            paramtype="double", default=0.0, min=0.0, max=3.14, configurable=True)
    gen.add("tilt_max", description="Maximum tilt angle in rad.",
            paramtype="double", default=0.65, min=0.0, max=3.14, configurable=True)
    gen.add("max_vel_tilt", description="The absolute value of the maximum rotational velocity for tilt in rad/s",
            paramtype="double", default= 1.0, min=0.0, configurable=True)
    gen.add("acc_lim_tilt", description="The acceleration limit in the tilt direction",
            paramtype="double", default=3.2, min=0.0, configurable=True)

    gen.add("suppress_pan_tilt_motion", description="Discard all full body trajectories.",
            paramtype="bool", default=False, configurable=True)

    gen.add("pan_tilt_alignment_bias", description="Scale for Pan-Tilt body velocity alignment cost function.",
            paramtype="double", default=1.0, min=0.0, configurable=True)
    gen.add("pan_tilt_alignment_k", description="Exponent for Pan-Tilt alignment scaling.",
            paramtype="double", default=2.0, min=0.0, configurable=True)
    gen.add("pan_alignment_critic", description="Cost for absolut pan angle larger than this is enlarged."
                                                "Set to a negative value to disable this cost.",
            paramtype="double", default=0.785, configurable=True)
    gen.add("tilt_alignment_critic",
            description="Costs for tilt angles larger than this (around tilt default) is enlarged."
                        "Set to a negative value to disable this cost.",
            paramtype="double", default=0.0, configurable=True)

    gen.add("poi_bias", description="Scale for the POI cost function.",
            paramtype="double", default=1.0, min=0.0, configurable=True)
    gen.add("min_distance_to_tracked_pose", description="Minimum distance between robot and the tracked pose. "
                                                        "If less than this value, the pan and tilt angles are set to their"
                                                        "default values."
                                                        "This value needs to be smaller than the typical distance to the"
                                                        "tracked pose to not disable the tracking behavior.",
            paramtype="double", default=0.1, configurable=True)

    gen.add("perception_path_tracking_bias", description="Scale for the perception path tracking cost function.",
            paramtype="double", default=1.0, min=0.0, configurable=True)
    gen.add("perception_path_tracking_look_ahead_distance", description="Look ahead distance for the perception"
                                                                        "path tracking cost function.",
            paramtype="double", default=1.0, min=0.0, configurable=True)

    gen.add("co_visibility_bias", description="Scale for the co-visibility cost function.",
            paramtype="double", default=1.0, min=0.0, configurable=True)
    gen.add("co_visibility_k", description="Exponent for co-visibility cost scaling.",
            paramtype="double", default=2.0, min=0.0, configurable=True)
    gen.add("co_visibility_n_min", description="Minimum number of features expected."
                                               "If number of features is less,"
                                               "this function converges to infinity cost.",
            paramtype="int", default=50, min=0, configurable=True)
    gen.add("co_visibility_n_min_invalid", description="If number of co-visibile features is less, "
                                                       "the trajectory is marked as invalid.",
            paramtype="int", default=10, min=0, configurable=True)