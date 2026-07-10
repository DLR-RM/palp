# this file is copied from https://gist.github.com/aminzabardast/cdddae35c367c611b6fd5efd5d63a326 as of Oct 19 2022
# and altered to match PEP style guides, removes unused code and renames variables.

import sys

import cv2
import numpy as np
import re


def read_pfm_as_uint8(filename, scaling_fixed_max=None):
    """Read PFM file and return image with values scaled to 255.

    The values in the PFM are mapped to values [0, 255].
    If no scaling_fixed_max is supplied, the mapping is dynamically and maps the max finite value in the pfm to 255.
    Otherwise, values in the PFM >= scaling_fixed_max are mapped to 255.

    :param filename: pfm filename
    :param scaling_fixed_max: maximum value to be mapped to 255
    :return: unit8 values numpy array
    """
    image, _ = read_pfm(filename)

    if np.min(image[np.isfinite(image)]) < 0.0:
        print('we assume that the cost is always non-negative')
        raise Exception

    if scaling_fixed_max is not None:
        if scaling_fixed_max < 0.0:
            raise
        else:
            scaling = 255.0 / scaling_fixed_max
    else:
        scaling = 255.0 / np.max(image[np.isfinite(image)])

    image *= scaling
    # In the aggregated cost map, we should only encounter inf but check for any non-finite value.
    # If we need more granular control how to treat inf and nan, check for them separately.
    image[np.isfinite(image) == False] = 0.0

    image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
    image = image.astype(np.uint8)

    return image


def read_pfm(filename):
    """Read a PFM file into a Numpy array.

    Note that it will have a shape of H x W, not W x H. Returns a tuple containing the loaded image and the scale
    factor from the file.

    :param filename: pfmfile name
    :return: numpy array
    """
    with open(filename, 'rb') as file_object:
        header = file_object.readline().rstrip()
        if header.decode('ascii') == 'PF':
            color = True
        elif header.decode('ascii') == 'Pf':
            color = False
        else:
            raise Exception('Not a PFM file.')

        dim_match = re.search(r'(\d+)\s(\d+)', file_object.readline().decode('ascii'))
        if dim_match:
            width, height = map(int, dim_match.groups())
        else:
            raise Exception('Malformed PFM header.')

        scale = float(file_object.readline().rstrip())
        if scale < 0:  # little-endian
            endian = '<'
            scale = -scale
        else:
            endian = '>'  # big-endian

        data = np.fromfile(file_object, endian + 'f')
        shape = (height, width, 3) if color else (height, width)

        return np.reshape(data, shape), scale


def write_pfm(filename, image, scale=1):
    """Write a Numpy array to a PFM file."""
    with open(filename, 'wb') as file_object:
        if image.dtype.name != 'float32':
            raise Exception('Image dtype must be float32.')

        if len(image.shape) == 3 and image.shape[2] == 3:  # color image
            color = True
        elif len(image.shape) == 2 or len(image.shape) == 3 and image.shape[2] == 1:  # greyscale
            color = False
        else:
            raise Exception('Image must have H x W x 3, H x W x 1 or H x W dimensions.')

        image = np.flip(image, axis=0)

        file_object.write(b'PF\n' if color else b'Pf\n')
        file_object.write(b'%d %d\n' % (image.shape[1], image.shape[0]))

        endian = image.dtype.byteorder

        if endian == '<' or endian == '=' and sys.byteorder == 'little':
            scale = -scale

        file_object.write(b'%f\n' % scale)

        image.tofile(file_object)
