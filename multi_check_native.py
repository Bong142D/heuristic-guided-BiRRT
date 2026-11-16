"""ctypes adapter for optional independent geometry acceleration (build command in .cpp)."""
import ctypes
import numpy as np


def install(checker, library):
    lib = ctypes.CDLL(str(library))
    doubles = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    bytes_ = np.ctypeslib.ndpointer(dtype=np.uint8, flags='C_CONTIGUOUS')
    lib.paths_distance.argtypes = [doubles, ctypes.c_int, doubles, ctypes.c_int]
    lib.paths_distance.restype = ctypes.c_double
    lib.path_clearance.argtypes = [doubles, ctypes.c_int, bytes_, ctypes.c_int,
                                  ctypes.c_double, ctypes.c_double, ctypes.c_double]
    lib.path_clearance.restype = ctypes.c_double

    def distance(p, q):
        p, q = np.ascontiguousarray(p, dtype=float), np.ascontiguousarray(q, dtype=float)
        return lib.paths_distance(p, len(p), q, len(q))

    def clearance(p, grid, reach):
        p = np.ascontiguousarray(p, dtype=float)
        grid = np.ascontiguousarray(grid, dtype=np.uint8)
        return lib.path_clearance(p, len(p), grid, checker.mc.GRID,
                                  float(checker.mc.ORIGIN[0]), checker.mc.RES, reach)

    checker.paths_min_distance = distance
    checker.clearance = clearance
