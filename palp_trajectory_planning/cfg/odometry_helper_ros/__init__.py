# Generic set of parameters to use with OdometryHelperROS for robot navigation
# To use:
#
#  from odometry_helper_ros import add_odometry_helper_ros_params
#  gen = ParameterGenerator()
#  add_odometry_helper_ros_params(gen)
#  ...

def add_odometry_helper_ros_params(gen):
    gen.add("ignore_odometry", description="Weather to ignore odometry and always set to zero",
            paramtype="bool", default=False, configurable=True)

    gen.add("odometry_lp_alpha", description="Low pass filter constant for the subscribed odometry",
            paramtype="double", default=0.5, configurable=True)
    gen.add("odometry_cutoff", description="Sets the estimated odometry to zero if below this value.",
            paramtype="double", default=0.001, configurable=True)

    gen.add("get_odometry_from_tf_lookup", description="Weather to get odometry from tf or from odometry topic.",
            paramtype="bool", default=False, configurable=True)
    gen.add("delta_time",
            description="Time difference (into the past) for looking up the transforms."
                        "This number should roughly be 1 / the frequency global_frame -> robot_frame is published.",
            paramtype="double", default=0.1, min=0.0, configurable=True)
    gen.add("odometry_from_tf_lookup_rate",
            description="The rate at which the tf lookup thread runs."
                        "This number should roughly be the frequency global_frame -> robot_frame is published.",
            paramtype="double", default=10.0, min=0.0, configurable=True)