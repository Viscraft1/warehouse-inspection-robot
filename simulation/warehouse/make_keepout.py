"""Extract newly painted black regions without changing the localization map."""
import argparse
import math
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageOps
import yaml


def load_clearance_mask(map_path, keepout_path=None):
    """Use shelf geometry when present, otherwise check known map free space."""
    path = Path(keepout_path or map_path)
    metadata = yaml.safe_load(path.read_text())
    image = Image.open(path.parent/metadata['image']).convert('L')
    if keepout_path:
        return metadata, image, 'shelf_mask'
    free_thresh = min(metadata['free_thresh'], .196)
    negate = metadata.get('negate', 0)
    mask = image.point(lambda p: 255 if p != 205 and
                       (p/255 if negate else 1-p/255) < free_thresh else 0)
    return metadata, mask, 'map_free_space'


def has_shelf_clearance(mask, metadata, x, y, radius=.30):
    """Check a circular footprint against the original painted shelf cells."""
    res = metadata['resolution']
    cx = (x-metadata['origin'][0])/res
    cy = mask.height-(y-metadata['origin'][1])/res
    if not (0 <= cx < mask.width and 0 <= cy < mask.height):
        return False
    span = math.ceil(radius/res)+1
    for py in range(max(0, math.floor(cy)-span), min(mask.height, math.floor(cy)+span+1)):
        for px in range(max(0, math.floor(cx)-span), min(mask.width, math.floor(cx)+span+1)):
            if mask.getpixel((px, py)) == 0:
                dx = max(px-cx, 0., cx-px-1)
                dy = max(py-cy, 0., cy-py-1)
                if math.hypot(dx, dy)*res < radius-1e-6:
                    return False
    return True


def make_keepout(map_path, annotation_path):
    map_path = Path(map_path)
    metadata = yaml.safe_load(map_path.read_text())
    original = Image.open(map_path.parent / metadata['image']).convert('L')
    annotation = Image.open(annotation_path).convert('L')
    if annotation.size != original.size:
        raise ValueError('Annotation must retain the original pixel dimensions')
    changed = ImageChops.difference(original, annotation)
    added = ImageChops.multiply(changed.point(lambda v: 255 if v > 40 else 0),
                               annotation.point(lambda v: 255 if v < 64 else 0))
    if not added.getbbox():
        raise ValueError('No newly painted black regions found')
    # Fill original black obstacle pixels enclosed by the new painted regions.
    padded = ImageOps.expand(added, border=1, fill=0).convert('RGB')
    ImageDraw.floodfill(padded, (0, 0), (128, 128, 128))
    region = padded.convert('L').crop((1, 1, original.width + 1, original.height + 1))
    mask = region.point(lambda v: 255 if v == 128 else 0)
    path = map_path.with_name(map_path.stem + '_keepout.yaml')
    image_path = path.with_suffix('.pgm')
    mask.save(image_path)
    metadata.update(image=image_path.name, mode='trinary', negate=0,
                    occupied_thresh=.65, free_thresh=.196)
    path.write_bytes(yaml.safe_dump(metadata).encode('utf-8'))
    return path


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('map')
    parser.add_argument('annotation')
    args = parser.parse_args()
    print(make_keepout(args.map, args.annotation))
