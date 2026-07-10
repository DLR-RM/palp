# Generic set of parameters to use for robot_geometry
# To use:
#
#  from robot_geometry import add_robot_geometry_params
#  gen = ParameterGenerator()
#  add_robot_geometry_params(gen)
#  ...
#
def add_robot_geometry_params(gen):
    gen.add("footprint", description="The footprint of the robot specified in the robot_base_frame coordinate frame as a"
                                     " list in the format: [ [x1, y1], [x2, y2], ...., [xn, yn] ].",
            paramtype="std::string", default="[[0.5, 0.5],[-0.5, 0.5], [-0.5, -0.5], [0.5, -0.5]]", configurable=True)

    gen.add("footprint_padding", description="How much to pad (increase the size of) the footprint, in meters.",
            paramtype="double", default=0.1, configurable=True)
