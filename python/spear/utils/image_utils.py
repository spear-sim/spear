#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import numpy as np
import spear


def get_proxy_ids_bgra_uint8_as_uint32(proxy_ids_bgra_uint8):
    return proxy_ids_bgra_uint8.view(np.uint32).reshape(proxy_ids_bgra_uint8.shape[:2]) & 0x00ffffff

def get_proxy_ids_rgba_float16_as_uint32(proxy_ids_rgba_float16):
    proxy_ids_bgra_float16 = proxy_ids_rgba_float16[:,:,[2,1,0,3]]
    proxy_ids_bgra_uint8 = np.round(proxy_ids_bgra_float16*255.0).astype(np.uint8)
    return get_proxy_ids_bgra_uint8_as_uint32(proxy_ids_bgra_uint8=proxy_ids_bgra_uint8)

def tone_map_hypersim(image, mask, as_dict=None):

    image = image.astype(np.float64)

    gamma                             = 1.0/2.2   # standard gamma correction exponent
    inv_gamma                         = 1.0/gamma
    percentile                        = 90        # we want this percentile brightness value in the unmodified image...
    brightness_nth_percentile_desired = 0.8       # ...to be this bright after scaling

    if np.count_nonzero(mask) == 0:
        scale = 1.0 # if there are no valid pixels, then set scale to 1.0
    else:
        brightness      = 0.3*image[:,:,0] + 0.59*image[:,:,1] + 0.11*image[:,:,2] # "CCIR601 YIQ" method for computing brightness
        brightness_mask = brightness[mask]

        eps                               = 0.0001 # if the nth percentile brightness value in the unmodified image is less than this, set the scale to 0.0 to avoid divide-by-zero
        brightness_nth_percentile_current = np.percentile(brightness_mask, percentile)

        if brightness_nth_percentile_current < eps:
            scale = 0.0
        else:

            # Snavely uses the following expression in the code at https://github.com/snavely/pbrs_tonemapper/blob/master/tonemap_rgbe.py:
            # scale = np.exp(np.log(brightness_nth_percentile_desired)*inv_gamma - np.log(brightness_nth_percentile_current))
            #
            # Our expression below is equivalent, but is more intuitive, because it follows more directly from the expression:
            # (scale*brightness_nth_percentile_current)^gamma = brightness_nth_percentile_desired

            scale = np.power(brightness_nth_percentile_desired, inv_gamma) / brightness_nth_percentile_current

    image_tone_map = np.power(np.maximum(scale*image, 0.0), gamma)

    if as_dict is not None:
        assert as_dict
        return {"image_tone_map": image_tone_map, "scale": scale, "gamma": gamma}
    else:
        return image_tone_map

# Map data values to [0, 1] for visualization, where min maps to 0.0 and max maps to 1.0, and clip the result to [0, 1].
# If min or max aren't specified, they are inferred from the range of finite data values. Non-finite data values are
# left unmodified, so they can be visualized as errors by save_image(...). If there aren't any finite data values, there
# is nothing to normalize, so we return the input data unmodified.
def normalize(data, min=None, max=None):

    # compute in at least float32, because float16 data (e.g., from 16-bit render targets) can overflow when we subtract min
    data = data.astype(np.promote_types(data.dtype, np.float32))

    finite_mask = np.isfinite(data)
    finite_data = data[finite_mask]
    if finite_data.size == 0:
        return data

    if min is None:
        min = np.min(finite_data)
    if max is None:
        max = np.max(finite_data)

    eps = 0.000001 # if min and max are equal, avoid dividing by zero
    normalized_data = np.clip((data - min) / np.maximum(max - min, eps), 0.0, 1.0)
    return np.where(finite_mask, normalized_data, data)

# Save an image to disk. We assume that uint8 images are BGR(A) (e.g., the native channel order of Unreal's 8-bit render
# targets), and that floating-point images are RGB(A) (e.g., the native channel order of Unreal's floating-point render
# targets) with values in [0, 1]. Floating-point images are clipped to [0, 1] before being converted to uint8, and
# non-finite pixels are saved as bright pink to make them easy to spot. Images can have 3 or 4 channels, and we drop
# any alpha channel, rather than saving an alpha channel that might make the image look transparent. Single-channel
# images (i.e., 2D arrays) are visualized with colormap (e.g., cv2.COLORMAP_JET), or with cv2.COLORMAP_VIRIDIS if
# colormap is None to match matplotlib's default colormap.
def save_image(image, image_file, colormap=None):
    import cv2 # imported lazily because importing cv2 is slow and our usage is confined to a few functions

    assert image.dtype == np.uint8 or np.issubdtype(image.dtype, np.floating)
    assert image.ndim == 2 or (image.ndim == 3 and image.shape[2] in [3, 4])

    image_dtype = image.dtype

    if image.dtype == np.uint8:
        if image.ndim == 3:
            image = image[:,:,[0,1,2]] # BGR(A) -> BGR
    else:
        if image.ndim == 3:
            image = image[:,:,[2,1,0]] # RGB(A) -> BGR
        if image.ndim == 2:
            non_finite_mask = np.logical_not(np.isfinite(image))
        else:
            non_finite_mask = np.logical_not(np.all(np.isfinite(image), axis=2))
        image = (np.clip(np.nan_to_num(image), 0.0, 1.0)*255.0).astype(np.uint8)

    if image.ndim == 2:
        if colormap is None:
            colormap = cv2.COLORMAP_VIRIDIS
        image = cv2.applyColorMap(image, colormap)

    if image_dtype != np.uint8:
        image[non_finite_mask] = [255, 0, 255] # bright pink (in BGR)

    spear.log("Saving image: ", image_file)
    success = cv2.imwrite(image_file, image)
    assert success

# Save an image for each component in component_descs, where each component_desc is a dict with "name", "data", and
# "visualize_func" keys. Images are saved to images_dir/name/frame_index.png. See save_image(...) for colormap.
def save_images(component_descs, images_dir, frame_index, colormap=None):
    for component_desc in component_descs:
        image_file = spear.path.realpath(images_dir, component_desc["name"], f"{frame_index:04d}.png")
        image = component_desc["visualize_func"](data=component_desc["data"])
        save_image(image=image, image_file=image_file, colormap=colormap)
