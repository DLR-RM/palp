# Generic set of parameters to use with tf2 for robot navigation
# To use:
#
#  from tf_lookup import add_generic_tf_lookup_params
#  gen = ParameterGenerator()
#  add_generic_tf_lookup_params(gen)
#  ...

def add_generic_tf_lookup_params(gen):
    gen.add("waitForTransform_timeout", description="Maximum time to wait for a transform using tf::waitForTransform.",
            paramtype="double", default=1.0, configurable=True)

    gen.add("global_frame", description="",
            paramtype="std::string", default="odom", configurable=True)

    gen.add("robot_frame", description="",
            paramtype="std::string", default="base_link", configurable=True)

    gen.add("tcp_base_frame", description="",
            paramtype="std::string", default="tcp_base", configurable=True)

    gen.add("tcp_frame", description="",
            paramtype="std::string", default="tcp", configurable=True)