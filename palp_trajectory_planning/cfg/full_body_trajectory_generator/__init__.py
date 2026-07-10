# Generic set of parameters to use with base local planners
# To use:
#
#  from trajectory_generator import add_full_body_trajectory_generator_params
#  gen = ParameterGenerator()
#  add_full_body_trajectory_generator_params(gen)
#  ...
#
def add_full_body_trajectory_generator_params(gen):
    gen.add("pan_vel_samples", description="The number of samples to use when exploring the pan velocity space",
            paramtype="int", default=10, min=1, configurable=True)
    gen.add("tilt_vel_samples", description="The number of samples to use when exploring the tilt velocity space",
            paramtype="int", default=10, min=1, configurable=True)
    gen.add("repect_perception_cost_for_planning", description="If perception cost is used for trajectory scoring",
            paramtype="bool", default=True, configurable=True)
    gen.add("insert_zero_velocity_sample",description="If velocity samples cross zero, insert zero ADDITIONAL sample"
                                                      " at zero.",
            paramtype="bool", default=False, configurable=True)