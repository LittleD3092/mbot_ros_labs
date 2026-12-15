"""Pictures of the competition's AprilTags (Custom48h12), drawn by the apriltag library."""
import ctypes
import glob
import os


def tag_pngs(ids, folder):
    """Write <folder>/tag<id>.png for each ID, 10 pixels a cell."""
    import cv2
    import numpy as np
    lib = ctypes.CDLL(sorted(glob.glob('/opt/ros/*/lib/**/libapriltag.so*', recursive=True))[0])

    class Image(ctypes.Structure):
        _fields_ = [(n, ctypes.c_int32) for n in ('width', 'height', 'stride')] + [('buf', ctypes.POINTER(ctypes.c_uint8))]
    lib.tagCustom48h12_create.restype = ctypes.c_void_p
    lib.apriltag_to_image.restype = ctypes.POINTER(Image)
    lib.apriltag_to_image.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    family = lib.tagCustom48h12_create()
    for i in ids:
        im = lib.apriltag_to_image(family, i).contents
        a = np.ctypeslib.as_array(im.buf, (im.height, im.stride))[:, :im.width].copy().repeat(10, 0).repeat(10, 1)
        cv2.imwrite(os.path.join(folder, f'tag{i}.png'), cv2.cvtColor(a, cv2.COLOR_GRAY2BGR))
