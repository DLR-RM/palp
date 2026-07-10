# Generic set of parameters to use with tf2 for robot navigation
# To use:
#
#  from full_body_trajectory_visualizer import add_full_body_trajectory_visualizer_params
#  gen = ParameterGenerator()
#  add_generic_tf_lookup_params(gen)
#  ...

def add_full_body_trajectory_visualizer_params(gen):
    gen.add("full_body_trajecotory_visualizer_line_width",
            description="Line width for the visualized body trajectory.",
            paramtype="double", default=0.01, min=0.0, configurable=True)

    gen.add("full_body_trajecotory_visualizer_arrow_length",
            description="Arrow length for the visualized camera orientation.",
            paramtype="double", default=0.5, min=0.0, configurable=True)
    gen.add("full_body_trajecotory_visualizer_shaft_diameter",
            description="Shaft diameter for the visualized camera orientation.",
            paramtype="double", default=0.01, min=0.0, configurable=True)
    gen.add("full_body_trajecotory_visualizer_head_diameter",
            description="Head diameter for the visualized camera orientation.",
            paramtype="double", default=0.05, min=0.0, configurable=True)
    gen.add("full_body_trajecotory_visualizer_head_length",
            description="Head length diameter for the visualized camera orientation.",
            paramtype="double", default=0.1, min=0.0, configurable=True)