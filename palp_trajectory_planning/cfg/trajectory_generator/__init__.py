# Generic set of parameters to use with base local planners
# To use:
#
#  from trajectory_generator import add_trajectory_generator_params
#  gen = ParameterGenerator()
#  add_trajectory_generator_params(gen)
#  ...
#
def add_trajectory_generator_params(gen):
    gen.add("max_vel_trans", description="The absolute value of the maximum translational velocity for the robot in m/s",
            paramtype="double", default=0.55, min=0.0, configurable=True)
    gen.add("min_vel_trans", description="The absolute value of the minimum translational velocity for the robot in m/s",
             paramtype="double", default=0.1, min=0.0, configurable=True)

    gen.add("max_vel_x", description="The maximum x velocity for the robot in m/s",
             paramtype="double", default=0.55, configurable=True)
    gen.add("min_vel_x", description="The minimum x velocity for the robot in m/s",
             paramtype="double", default=0.0, configurable=True)

    gen.add("max_vel_y", description="The maximum y velocity for the robot in m/s",
             paramtype="double", default=0.1, configurable=True)
    gen.add("min_vel_y", description="The minimum y velocity for the robot in m/s",
             paramtype="double", default=-0.1, configurable=True)

    gen.add("max_vel_theta", description="The absolute value of the maximum rotational velocity for the robot in rad/s",
             paramtype="double", default= 1.0, min=0.0, configurable=True)
    gen.add("min_vel_theta", description="The absolute value of the minimum rotational velocity for the robot in rad/s",
             paramtype="double", default=0.4, min=0.0, configurable=True)

    gen.add("acc_lim_x", description="The acceleration limit of the robot in the x direction",
             paramtype="double", default=2.5, min=0.0, configurable=True)
    gen.add("acc_lim_y", description="The acceleration limit of the robot in the y direction",
             paramtype="double", default=2.5, min=0.0, configurable=True)
    gen.add("acc_lim_theta", description="The acceleration limit of the robot in the theta direction",
             paramtype="double", default=3.2, min=0.0, configurable=True)
    gen.add("acc_lim_trans", description="The absolute value of the maximum translational acceleration for the robot in m/s^2",
             paramtype="double", default=0.1, min=0.0, configurable=True)
