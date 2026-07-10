import glob
import re
import os


def extract_number_from_end(filename):
    # Extract the numerical part of the filename from the end
    match = re.search(r'(\d+)(?=\D*$)', filename[::-1])
    return int(match.group()[::-1]) if match else -1


def glob_filenames(filename_pattern):
    return sorted([filename for filename in glob.glob(filename_pattern)], key=extract_number_from_end)


def get_data_directory():
    return "test/data"


def get_data_input_directory():
    return get_data_directory()


def get_full_data_input_name(data_name):
    return os.path.join(get_data_input_directory(), data_name)


def get_data_output_directory():
    return os.path.join(get_data_directory(), "output")


def get_full_data_output_name(data_name):
    return os.path.join(get_data_output_directory(), data_name)


def get_visualization_output_directory():
    output_directory = "test/data/output/visualization"

    if not os.path.exists(output_directory):
        os.mkdir(output_directory)

    return output_directory


def get_full_data_visualization_output_name(data_name):
    return os.path.join(get_visualization_output_directory(), data_name)
