"""Check whether an explored raster supports the inspection course."""

from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

from dual_inspection.office import BAYS, HOMES, ROUTES, STATIONS, make_world


def read_grid(path):
    info = yaml.safe_load(path.read_text())
    with Image.open(path.parent / info['image']) as picture:
        cells = np.flipud(np.asarray(picture.convert('L')))
    return cells, np.asarray(info['origin'][:2]), info['resolution']


def validate_explored_map(path, map_repo):
    """Use the reference only after exploration, for coverage measurement."""
    pixels, origin, resolution = read_grid(path)
    free = pixels == 254
    clearance = ndimage.distance_transform_edt(free) * resolution
    components, _ = ndimage.label(clearance >= 0.22)
    records = {**STATIONS, **HOMES,
               **{f'{side}_{name}_bay': pose for side, bays in BAYS.items() for name, pose in bays.items()}}
    rows, cols = np.indices(pixels.shape)
    y = origin[1] + (rows + 0.5) * resolution
    x = origin[0] + (cols + 0.5) * resolution

    def point_components(px, py):
        near = (x - px) ** 2 + (y - py) ** 2 <= 0.15 ** 2
        return set(components[near]) - {0}

    home = point_components(*HOMES['robot1'][:2])
    unreachable = [name for name, pose in records.items() if not (point_components(*pose[:2]) & home)]
    blocked_routes = []
    for name, (start, end) in ROUTES.items():
        samples = np.linspace(start, end, math_sample_count(start, end, resolution))
        if any(not (point_components(*point) & home) for point in samples):
            blocked_routes.append(name)

    with TemporaryDirectory(prefix='office-coverage-') as directory:
        make_world(directory, map_repo)
        reference, ref_origin, ref_res = read_grid(Path(directory) / 'lab.yaml')
    ref_y, ref_x = np.nonzero(reference == 254)
    centers = ref_origin + (np.column_stack((ref_x, ref_y)) + 0.5) * ref_res
    projected = np.floor((centers - origin) / resolution).astype(int)
    col, row = projected.T
    valid = (col >= 0) & (col < pixels.shape[1]) & (row >= 0) & (row < pixels.shape[0])
    seen = np.count_nonzero(pixels[row[valid], col[valid]] != 205)
    return {
        'reference_free_area_observed_percent': round(100 * seen / len(ref_x), 2),
        'unreachable_points': unreachable,
        'blocked_routes': blocked_routes,
        'inspection_ready': not unreachable and not blocked_routes,
    }


def math_sample_count(start, end, resolution):
    # A point every two cells is sufficient to check straight corridor segments.
    return int(np.linalg.norm(np.asarray(end) - start) / (2 * resolution)) + 2
