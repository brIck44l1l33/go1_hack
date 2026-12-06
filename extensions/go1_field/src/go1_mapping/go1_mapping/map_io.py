"""Export ROS OccupancyGrid in a new directory, without overwriting existing maps."""
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import yaml


def save_grid(output, *, width, height, resolution, origin, data, frame, stamp):
    if width <= 0 or height <= 0 or len(data) != width * height:
        raise ValueError('Invalid map dimensions')
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Invalid resolution')
    if len(origin) != 3 or not all(math.isfinite(x) for x in origin):
        raise ValueError('Invalid planar origin')
    if any(v < -1 or v > 100 for v in data):
        raise ValueError('Occupancy values must be -1 or 0..100')
    occupied = sum(v >= 65 for v in data)
    free = sum(0 <= v <= 25 for v in data)
    if not occupied or not free:
        raise ValueError('Map must contain both free and occupied cells')
    output = Path(output).expanduser().absolute()
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError('Choose a new map directory: ' + str(output))
    temp = Path(tempfile.mkdtemp(prefix='.map-', dir=str(output.parent)))
    claimed = False
    try:
        # ROS rows go bottom-to-top, PGM rows top-to-bottom.
        pixels = bytes(0 if data[y * width + x] >= 65 else
                       254 if 0 <= data[y * width + x] <= 25 else 205
                       for y in range(height - 1, -1, -1) for x in range(width))
        (temp / 'map.pgm').write_bytes(
            ('P5\n%d %d\n255\n' % (width, height)).encode('ascii') + pixels)
        (temp / 'map.yaml').write_text(yaml.safe_dump({
            'image': 'map.pgm', 'mode': 'trinary', 'resolution': resolution,
            # free_thresh 0.196: серый 205 ((255-205)/255 = 0.196) должен читаться map_server как
            # «неизвестно». С 0.25 вся неисследованная область загружалась бы свободной.
            'origin': list(origin), 'negate': 0, 'occupied_thresh': 0.65,
            'free_thresh': 0.196}, sort_keys=False))
        (temp / 'map.json').write_text(json.dumps({
            'frame_id': frame, 'stamp': stamp, 'width': width, 'height': height,
            'resolution_m': resolution, 'occupied_cells': occupied,
            'free_cells': free, 'unknown_or_intermediate_cells': len(data)-occupied-free,
            'origin': list(origin)}, indent=2) + '\n')
        # Atomic directory claim prevents overwriting even with concurrent savers.
        output.mkdir()
        claimed = True
        for name in ('map.pgm', 'map.json', 'map.yaml'):
            os.replace(temp / name, output / name)
    except BaseException:
        if claimed:
            shutil.rmtree(output)
        raise
    finally:
        shutil.rmtree(temp)
    return output
