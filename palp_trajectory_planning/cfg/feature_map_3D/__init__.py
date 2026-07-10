# Generic set of parameters to use with base local planners
# To use:
#
#  from feature_map import add_feature_map_3D_params
#  gen = ParameterGenerator()
#  add_feature_map_3D_params(gen)
#  ...
#

def add_feature_map_3D_params(gen):
    gen.add("max_distance_for_co_visibility", description="Points with a larger distance to the TCP are discarded.",
            paramtype="double", default=4.0, min=0.0, configurable=True)
    gen.add("voxel_size", description="Size of the voxel in the Feature map. Larger values reduce computation time."
                                      "Only used by OccupancyFeatureMap3D.",
            paramtype="double", default=0.05, min=0.01, configurable=True)
    gen.add("feature_map_size", description="Size the Feature map, expanding half of this size into each direction."
                                "Only used by OccupancyFeatureMap3D.",
            paramtype="double", default=10.0, min=0.01, configurable=True)
    gen.add("nth_pixel", description="Skip n pixel for ray casting to check visibility in Feature map. Larger values"
                                     "reduce computation time. A good guess is to approximate the numbers of pixel a"
                                     "voxel is projected to in the camera at the average feature distance."
                                     "Only used by OccupancyFeatureMap3D.",
            paramtype="int", default=25, min=1, configurable=True)
    gen.add("feature_map_alpha", description="Decaying factor when fusing features."
                                             "Only used by OccupancyFeatureMap3D.",
            paramtype="double", default=0.5, min=0.0, max=1.0, configurable=True)
    gen.add("use_ray_tracing", description="Use projection or ray tracing to calculate visibility of features."
                                           "Only used by OccupancyFeatureMap3D.",
            paramtype="bool", default=False, configurable=True)