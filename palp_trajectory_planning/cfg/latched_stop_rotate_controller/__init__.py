# Generic set of parameters to use with latched_stop_rotate_controller
# To use:
#
#  from latched_stop_rotate_controller import add_latched_stop_rotate_controller_params
#  gen = ParameterGenerator()
#  add_latched_stop_rotate_controller_params(gen)
#  ...
#

def add_latched_stop_rotate_controller_params(gen):
    gen.add("xy_goal_tolerance", description="Within what maximum distance we consider the robot to be in goal",
            paramtype="double", default=0.1, configurable=True)
    gen.add("yaw_goal_tolerance", description="Within what maximum angle difference we consider the robot to face goal direction",
            paramtype="double", default=0.1, configurable=True)

    gen.add("latch_xy_goal_tolerance", description="Latch weather the the robot was in the goal area",
            paramtype="bool", default=True, configurable=True)

    gen.add("trans_stopped_vel", description="Below what maximum velocity we consider the robot to be stopped in translation",
            paramtype="double", default=0.1, configurable=True)
    gen.add("theta_stopped_vel", description="Below what maximum rotation velocity we consider the robot to be stopped in rotation",
            paramtype="double", default=0.1, configurable=True)
