#!/usr/bin/env python3

from palp_visualization.readers_writers.paths import get_full_data_input_name, \
    get_full_data_visualization_output_name
import unittest
import matplotlib.pyplot as plt
import matplotlib
from palp_visualization.visualizers.visualize_2d import *

import warnings
warnings.filterwarnings("ignore")
matplotlib.use('Cairo')  # or 'GTK3Agg' for interactive when uncommenting plt.show() below


class TestVisualizeEtna(unittest.TestCase):

    def test_visualize_etna(self):
        fig = plt.figure()
        plt.clf()

        # fig.canvas.set_window_title("Etna")

        ax = plt.gca()
        visualize_cost_map_and_plot_plan(ax,
                                         get_full_data_input_name("etna_aggregated_cost_map.pfm"),
                                         get_full_data_input_name("etna_plan.bag"))

        plt.savefig(get_full_data_visualization_output_name("etna.png"), bbox_inches='tight', pad_inches=0, dpi=900)
        # plt.show()


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('palp_visualization', 'test_visualize_etna', TestVisualizeEtna)
