"""Prepare local, source-linked overview images and crop candidates from a ROS2 bag."""

from collections import defaultdict
from collections.abc import Mapping
from contextlib import closing
from dataclasses import dataclass
import hashlib
import io
import json
import math
from pathlib import Path, PurePosixPath
import re
import sqlite3
import struct
from tempfile import TemporaryDirectory

from ultron.assessment import rubric


_ASSET_ID = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}')
_NS_PER_SECOND = 1_000_000_000
_SQLITE_MAX_INT = (1 << 63) - 1
_MIN_REGION_SIDE = 8
_JPEG_QUALITY = 95
_STAGE_IMAGE_LIMIT = 8
_STAGE_CROP_LIMIT = 6
_CONTEXT_VIEWS = 2
_MAX_EXPORT_SIDE = 1536


@dataclass(frozen=True)
class _Seed:
    time_s: float
    target: tuple
    regions: dict
    window_s: object = None


@dataclass(frozen=True)
class _Candidate:
    image: object
    message_id: int
    timestamp_ns: int
    cdr_sha256: str
    target_box: tuple
    target_quality: dict
    region_quality: dict
    rank: tuple


class _CDR:
    def __init__(self, raw):
        if len(raw) < 4 or raw[:2] != b'\x00\x01':
            raise ValueError('Expected little-endian CDR')
        self.raw = raw
        self.offset = 4

    def unpack(self, fmt, alignment=4):
        self.offset += (-(self.offset - 4)) % alignment
        values = struct.unpack_from('<' + fmt, self.raw, self.offset)
        self.offset += struct.calcsize('<' + fmt)
        return values

    def string(self):
        length, = self.unpack('I')
        end = self.offset + length
        raw = self.raw[self.offset:end]
        if end > len(self.raw) or not raw.endswith(b'\0'):
            raise ValueError('Invalid CDR string')
        self.offset = end
        return raw[:-1].decode('utf-8')


def _decode_rgb(raw, image_module):
    try:
        cdr = _CDR(raw)
        _, nanoseconds = cdr.unpack('iI')
        cdr.string()  # Header frame_id
        height, width = cdr.unpack('II')
        encoding = cdr.string()
        endianness, = cdr.unpack('B', alignment=1)
        step, length = cdr.unpack('II')
    except (struct.error, UnicodeDecodeError) as exc:
        raise ValueError('Invalid sensor_msgs/Image CDR header') from exc
    if encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unsupported camera encoding: {encoding}')
    if nanoseconds >= _NS_PER_SECOND or endianness not in (0, 1):
        raise ValueError('Invalid sensor_msgs/Image header fields')
    if not width or not height or step < width * 3 or length != height * step:
        raise ValueError('Image data length/stride mismatch')
    end = cdr.offset + length
    if end > len(raw) or len(raw) - end > 3:
        raise ValueError('Image payload length does not match the CDR header')
    return image_module.frombytes('RGB', (width, height), raw[cdr.offset:end],
                                  'raw', 'BGR' if encoding == 'bgr8' else 'RGB', step)


def _finite_seconds(value, name):
    if (type(value) not in (int, float) or not 0 <= value <= _SQLITE_MAX_INT / _NS_PER_SECOND
            or not math.isfinite(value)):
        raise ValueError(f'{name} must be a finite nonnegative number of seconds')
    return value


def _box(value, name):
    if (not isinstance(value, (list, tuple)) or len(value) != 4
            or any(type(edge) is not int or edge < 0 for edge in value)
            or value[2] <= value[0] or value[3] <= value[1]):
        raise ValueError(f'{name} box must have four nonnegative integer xyxy coordinates with positive area')
    return tuple(value)


@dataclass(frozen=True)
class _Export:
    margin: float
    side: object
    max_upscale: float
    resample: object


def _contains(outer, inner):
    return (outer[0] <= inner[0] < inner[2] <= outer[2]
            and outer[1] <= inner[1] < inner[3] <= outer[3])


def _read_catalog(catalog, route_keys):
    if not isinstance(catalog, Mapping):
        raise ValueError('Expected a catalog object')
    if type(catalog.get('synthetic', False)) is not bool or not isinstance(catalog.get('source', {}), Mapping):
        raise ValueError('Catalog synthetic must be a boolean and source an object')
    topic = catalog.get('rgb_topic')
    if not isinstance(topic, str) or not topic.strip():
        raise ValueError('Catalog rgb_topic must name the recorded RGB topic')
    start_ns = catalog.get('recording_start_ns')
    if start_ns is not None and (type(start_ns) is not int or not 0 <= start_ns <= _SQLITE_MAX_INT):
        raise ValueError('recording_start_ns must be a nonnegative integer nanosecond timestamp')
    assets = catalog.get('assets')
    if not isinstance(assets, list) or not assets:
        raise ValueError('Catalog assets must be a nonempty list')
    parsed = []
    known_ids = set()
    for asset in assets:
        if not isinstance(asset, Mapping):
            raise ValueError('Expected an asset object')
        asset_id = asset.get('asset_id')
        if (not isinstance(asset_id, str) or not _ASSET_ID.fullmatch(asset_id)
                or asset_id.endswith('.') or asset_id.casefold() in known_ids):
            raise ValueError('Each asset_id must be distinct and safe for a file path')
        known_ids.add(asset_id.casefold())
        description = asset.get('description', '')
        if not isinstance(description, str):
            raise ValueError(f'{asset_id} description must be text')
        seeds = asset.get('seeds')
        if not isinstance(seeds, list) or not seeds:
            raise ValueError(f'{asset_id} seeds must be a nonempty list of reviewed views')
        parsed_seeds = []
        for seed in seeds:
            if not isinstance(seed, Mapping):
                raise ValueError(f'{asset_id} seed must be an object')
            time_s = _finite_seconds(seed.get('time_s'), 'seed time_s')
            target = _box(seed.get('target_box_xyxy'), 'target')
            regions = seed.get('regions', {})
            if not isinstance(regions, Mapping):
                raise ValueError('Seed regions must map section keys to original-pixel boxes')
            parsed_regions = {}
            for section, value in regions.items():
                if section not in route_keys:
                    raise ValueError(f'Unknown evidence section: {section}')
                region = _box(value, section)
                if not _contains(target, region):
                    raise ValueError(f'{section} box lies outside target box for {asset_id}')
                parsed_regions[section] = region
            window = seed.get('window_s')
            if window is not None:
                _finite_seconds(window, 'seed window_s')
            parsed_seeds.append(_Seed(time_s, target, parsed_regions, window))
        parsed.append((asset_id, description, parsed_seeds))
    return topic, start_ns, parsed


def _quality(grey, box, np):
    x1, y1, x2, y2 = box
    if min(x2 - x1, y2 - y1) < _MIN_REGION_SIDE:
        return {'usable': False, 'reason': f'Region is too small ({x2 - x1} × {y2 - y1} px)'}
    region = grey[y1:y2, x1:x2]
    exposure = float(np.mean((region > 11) & (region < 244)))
    center = region[1:-1, 1:-1]
    laplacian = region[1:-1, :-2] + region[1:-1, 2:] + region[:-2, 1:-1] + region[2:, 1:-1] - 4 * center
    sharpness = float(laplacian.var())
    quality = {'sharpness': sharpness, 'exposure': exposure, 'score': sharpness * exposure}
    if exposure < 0.3:
        return dict(quality, usable=False, reason='Region is predominantly underexposed or overexposed')
    if not sharpness:
        return dict(quality, usable=False, reason='Region has no resolvable intensity edges')
    return dict(quality, usable=True)


def _sample_rows(rows, limit, center_ns):
    if len(rows) <= limit:
        return rows
    if limit == 1:
        return [min(rows, key=lambda row: (abs(row[1] - center_ns), row[0]))]
    last = len(rows) - 1
    return [rows[round(index * last / (limit - 1))] for index in range(limit)]


def _rank_window(db, topic_id, seed, start_ns, radius_ns, limit, image_module, np):
    center_ns = start_ns + round(seed.time_s * _NS_PER_SECOND)
    if seed.window_s is not None:  # boxes drawn on one exact frame must not be reused on a moving neighbour
        radius_ns = round(seed.window_s * _NS_PER_SECOND)
    lower = max(0, center_ns - radius_ns)
    upper = min(_SQLITE_MAX_INT, center_ns + radius_ns)
    rows = db.execute(
        'SELECT id, timestamp FROM messages WHERE topic_id = ? AND timestamp BETWEEN ? AND ? '
        'ORDER BY timestamp, id', (topic_id, lower, upper)
    ).fetchall() if lower <= upper else []
    sample = _sample_rows(rows, limit, center_ns)
    review = {
        'seed_time_s': seed.time_s,
        'window_s': radius_ns / _NS_PER_SECOND,
        'target_box_xyxy': list(seed.target),
        'window_frames': len(rows),
        'ranked_frames': len(sample),
        'region_gaps': {},
        'decode_errors': [],
    }
    best = None
    distinct_regions = set(seed.regions.values())
    for message_id, stamp in sample:
        raw, = db.execute('SELECT data FROM messages WHERE id = ?', (message_id,)).fetchone()
        try:
            image = _decode_rgb(raw, image_module)
        except ValueError as exc:
            review['decode_errors'].append({'source_message_id': message_id, 'reason': str(exc)})
            continue
        if not _contains((0, 0, image.width, image.height), seed.target):
            raise ValueError(f'Target box at {seed.time_s:g}s lies outside frame {message_id} ({image.width} × {image.height} px)')
        grey = np.asarray(image.convert('L'), dtype=np.float32)
        target_quality = _quality(grey, seed.target, np)
        if not target_quality['usable']:
            continue
        region_quality = {box: _quality(grey, box, np) for box in distinct_regions}
        roi_scores = [quality['score'] for quality in region_quality.values() if quality['usable']]
        rank = (len(roi_scores), math.fsum(roi_scores), target_quality['score'],
                -abs(stamp - center_ns), -message_id)
        if best is None or rank > best.rank:
            best = _Candidate(image, message_id, stamp, hashlib.sha256(raw).hexdigest(),
                              seed.target, target_quality, region_quality, rank)
    if best is None:
        reason = 'No usable RGB frame in the reviewed window' if sample else 'No RGB frame in the reviewed window'
        review['gap'] = reason
        review['region_gaps'] = dict.fromkeys(seed.regions, reason)
    else:
        review.update(_provenance(best))
    return best, review


def _provenance(candidate):
    return {
        'source_message_id': candidate.message_id,
        'source_timestamp_ns': candidate.timestamp_ns,
        'source_cdr_sha256': candidate.cdr_sha256,
    }


def _padded(box, margin, size):
    """Grow a reviewed region so its surroundings stay visible and small frame-to-frame drift stays inside."""
    if not margin:
        return box
    x1, y1, x2, y2 = box
    dx = max(_MIN_REGION_SIDE, round((x2 - x1) * margin))
    dy = max(_MIN_REGION_SIDE, round((y2 - y1) * margin))
    return (max(0, x1 - dx), max(0, y1 - dy), min(size[0], x2 + dx), min(size[1], y2 + dy))


def _enlarged(image, export):
    """Interpolate a small crop so a vision model spends more than a few patches on it; adds no detail."""
    # Area-based, so a tall narrow sticker is enlarged as much as a square fitting of the same size.
    scale = min(export.max_upscale, export.side / math.sqrt(image.width * image.height),
                _MAX_EXPORT_SIDE / max(image.size)) if export.side else 1
    if scale <= 1:
        return image, 1
    return image.resize((round(image.width * scale), round(image.height * scale)), export.resample), scale


def _evidence_view(folder, relative_folder, asset_views, by_geometry, by_hash,
                   candidate, image, box, kind, quality, sections, region=None, scale=1):
    buf = io.BytesIO()
    image.save(buf, 'JPEG', quality=_JPEG_QUALITY, subsampling=0)
    data = buf.getvalue()
    digest = hashlib.sha256(data).hexdigest()
    geometry = (kind, box, digest)
    view = by_geometry.get(geometry)
    if view is not None:
        view['sections'] = sorted(set(view['sections']).union(sections))
        return view['image_id']

    image_id = f'view-{len(asset_views) + 1:03d}-{kind}'
    same_bytes = by_hash.get(digest)
    if same_bytes is None:
        path = relative_folder / f'{image_id}.jpg'
        (folder / path).write_bytes(data)
    else:
        path = same_bytes['path']
    view = {
        'image_id': image_id,
        'path': str(path),
        'sha256': digest,
        **_provenance(candidate),
        'source_image_size': list(candidate.image.size),
        'target_box_xyxy': list(candidate.target_box),
        'source_box_xyxy': list(box),
        'image_size': list(image.size),
        'scale': round(scale, 4),
        'kind': kind,
        'sections': sorted(sections),
        'quality': quality,
        'visibility': 'unverified_candidate',
    }
    if region is not None:
        view['region_box_xyxy'] = list(region)
    if same_bytes is not None:
        view['same_bytes_as'] = same_bytes['image_id']
    else:
        by_hash[digest] = view
    by_geometry[geometry] = view
    asset_views.append(view)
    return image_id


def _record_topic(db, topic):
    rows = db.execute('SELECT id, type, serialization_format FROM topics WHERE name = ?', (topic,)).fetchall()
    if len(rows) != 1 or rows[0][1:] != ('sensor_msgs/msg/Image', 'cdr'):
        raise ValueError(f'Expected one uncompressed CDR sensor_msgs/msg/Image topic named {topic}')
    topic_id = rows[0][0]
    row = db.execute('SELECT MIN(timestamp) FROM messages WHERE topic_id = ?', (topic_id,)).fetchone()
    if row[0] is None:
        raise ValueError(f'No recorded images in RGB topic {topic}')
    return topic_id, row[0]


def _stage_route(crops, overviews, by_id):
    """Keep the sharpest component crops first, then their source overviews, within one request's image limit."""
    crops = list(dict.fromkeys(crops))
    if len(crops) > _STAGE_CROP_LIMIT:
        kept = set(sorted(crops, key=lambda name: -by_id[name]['quality']['score'])[:_STAGE_CROP_LIMIT])
        crops = [name for name in crops if name in kept]
    sources = {by_id[name]['source_message_id'] for name in crops}
    overviews = [name for name in dict.fromkeys(overviews) if by_id[name]['source_message_id'] in sources]
    return (crops + overviews)[:_STAGE_IMAGE_LIMIT]


def _context_views(views):
    """Overviews most likely to show the whole ladder: target clear of the frame border, then sharpest."""
    def rank(view):
        x1, y1, x2, y2 = view['target_box_xyxy']
        width, height = view['source_image_size']
        whole = x1 > 1 and y1 > 1 and x2 < width - 1 and y2 < height - 1
        return (not whole, -view['quality']['score'])
    overviews = sorted((view for view in views if view['kind'] == 'overview'), key=rank)
    return [view['image_id'] for view in overviews[:_CONTEXT_VIEWS]]


def _prepare_asset(folder, asset, route_keys, rank_window, export):
    asset_id, description, seeds = asset
    relative_folder = PurePosixPath('assets', f'asset-{asset_id}')
    (folder / relative_folder).mkdir(parents=True)
    views, seed_reviews = [], []
    by_geometry, by_hash = {}, {}
    crop_routes, overview_routes = defaultdict(list), defaultdict(list)
    for seed in seeds:
        candidate, review = rank_window(seed)
        seed_reviews.append(review)
        if candidate is None:
            continue
        region_gaps = review['region_gaps']
        available = defaultdict(list)
        for key, box in seed.regions.items():
            quality = candidate.region_quality[box]
            if quality['usable']:
                available[box].append(key)
            else:
                region_gaps[key] = quality['reason']
        overview = _evidence_view(
            folder, relative_folder, views, by_geometry, by_hash, candidate, candidate.image,
            (0, 0, *candidate.image.size), 'overview', candidate.target_quality,
            [key for keys in available.values() for key in keys],
        )
        review.update(overview_image_id=overview, crop_image_ids={})
        for box, keys in available.items():
            source = _padded(box, export.margin, candidate.image.size)
            crop, scale = _enlarged(candidate.image.crop(source), export)
            image_id = _evidence_view(
                folder, relative_folder, views, by_geometry, by_hash, candidate,
                crop, source, 'crop', candidate.region_quality[box], keys, region=box, scale=scale,
            )
            for key in keys:
                crop_routes[key].append(image_id)
                overview_routes[key].append(overview)
                review['crop_image_ids'][key] = image_id

    by_id = {view['image_id']: view for view in views}
    routes = {key: _stage_route(crop_routes[key], overview_routes[key], by_id) for key in route_keys}
    # A section without a reviewed component region still gets whole-ladder context, so the form row
    # carries an observation and a specific evidence request instead of silence. Sticker reading does not:
    # an overview cannot resolve it.
    context = _context_views(views)
    context_only = [key for key in route_keys if key != 'label' and not routes[key] and context]
    for key in context_only:
        routes[key] = list(context)
        for name in context:
            by_id[name]['sections'] = sorted(set(by_id[name]['sections']) | {key})
    if 'identity' not in context_only:  # type, material and rung count need the whole ladder, not only a label
        routes['identity'] = list(dict.fromkeys(routes['identity'] + context))[:_STAGE_IMAGE_LIMIT]
        for name in routes['identity']:
            by_id[name]['sections'] = sorted(set(by_id[name]['sections']) | {'identity'})
    return {
        'asset_id': asset_id,
        'description': description,
        'context_only': context_only,
        'views': views,
        'sections': {key: values for key, values in routes.items() if key not in ('identity', 'label')},
        'identity': routes['identity'],
        'label': routes['label'],
        'seed_reviews': seed_reviews,
    }


def _review_sheets(folder, assets, start_ns, image_module, draw_module):
    items = [(asset['asset_id'], view) for asset in assets for view in asset['views']]
    columns, rows = 4, 5
    width, height = 320, 218
    sheets = []
    for left in range(0, len(items), columns * rows):
        page = items[left:left + columns * rows]
        page_rows = (len(page) + columns - 1) // columns
        sheet = image_module.new('RGB', (columns * width, page_rows * height), '#202020')
        draw = draw_module.Draw(sheet)
        for i, (asset_id, view) in enumerate(page):
            x, y = (i % columns) * width, (i // columns) * height
            with image_module.open(folder / view['path']) as preview:
                preview.thumbnail((width - 8, height - 38))
                sheet.paste(preview, (x + 4, y))
            time_s = (view['source_timestamp_ns'] - start_ns) / _NS_PER_SECOND
            draw.text((x + 4, y + height - 35), f'{asset_id[:22]}  {view["image_id"]}  {time_s:.3f}s', fill='white')
            draw.text((x + 4, y + height - 18), ', '.join(view['sections']) or 'Context', fill='white')
        path = f'review-{len(sheets) + 1:02d}.jpg'
        sheet.save(folder / path, 'JPEG', quality=88)
        sheets.append(path)
    return sheets


def prepare_recording(database, catalog, output, window_s=0.4, candidates_per_seed=25,
                      crop_margin=0.2, crop_side=800, max_upscale=6):
    """Rank frames around reviewed seeds and write a fresh evidence folder.

    Times are relative to catalog ``recording_start_ns`` when supplied, otherwise
    to the first RGB message. Boxes are half-open xyxy in original camera pixels.
    Catalog regions route unverified candidates. Crops and their overviews share
    the same source frame and require visual review for inspection coverage.

    Each crop keeps ``crop_margin`` of its size as surrounding context and is
    interpolated towards ``crop_side`` × ``crop_side`` pixels of area (at most
    ``max_upscale`` times); ``source_box_xyxy``, ``region_box_xyxy`` and ``scale``
    tie it back to the frame. ``crop_margin=0, crop_side=None`` exports the
    reviewed pixels unchanged.
    """
    import numpy as np
    from PIL import Image, ImageDraw

    window_s = _finite_seconds(window_s, 'window_s')
    if type(candidates_per_seed) is not int or candidates_per_seed < 1:
        raise ValueError('candidates_per_seed must be a positive integer')
    if type(crop_margin) not in (int, float) or not 0 <= crop_margin <= 1:
        raise ValueError('crop_margin must be between 0 and 1')
    if crop_side is not None and (type(crop_side) is not int or not _MIN_REGION_SIDE <= crop_side <= _MAX_EXPORT_SIDE):
        raise ValueError('crop_side must be a pixel count or None')
    if type(max_upscale) not in (int, float) or not 1 <= max_upscale <= 8:
        raise ValueError('max_upscale must be between 1 and 8')
    export = _Export(crop_margin, crop_side, max_upscale, Image.LANCZOS)
    route_keys = tuple(section['key'] for section in rubric('inspection_v2')['sections']) + ('identity', 'label')
    source = {}
    if not isinstance(catalog, Mapping):
        raw = Path(catalog).read_bytes()
        catalog = json.loads(raw.decode('utf-8'))
        source = {'catalog_sha256': hashlib.sha256(raw).hexdigest()}
    topic, specified_start, assets = _read_catalog(catalog, route_keys)
    database = Path(database).resolve(strict=True)
    output = Path(output)
    if output.exists() or output.is_symlink():
        raise FileExistsError(f'Evidence output already exists: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    radius_ns = round(window_s * _NS_PER_SECOND)

    with TemporaryDirectory(prefix='.inspection-evidence-', dir=output.parent) as tmp:
        staged = Path(tmp)
        with closing(sqlite3.connect(database.as_uri() + '?mode=ro', uri=True)) as db:
            db.execute('BEGIN')
            topic_id, first_rgb_ns = _record_topic(db, topic)
            start_ns = first_rgb_ns if specified_start is None else specified_start

            def rank_window(seed):
                return _rank_window(db, topic_id, seed, start_ns, radius_ns, candidates_per_seed, Image, np)

            prepared = [_prepare_asset(staged, asset, route_keys, rank_window, export) for asset in assets]
        review = _review_sheets(staged, prepared, start_ns, Image, ImageDraw)
        manifest = {
            'version': 'ultron.inspection_evidence.v1',
            'rgb_topic': topic,
            'recording_start_ns': start_ns,
            'first_rgb_timestamp_ns': first_rgb_ns,
            'window_s': window_s,
            'candidates_per_seed': candidates_per_seed,
            'crop_margin': crop_margin,
            'crop_side': crop_side,
            'max_upscale': max_upscale,
            'synthetic': catalog.get('synthetic', False),
            'source': {**catalog.get('source', {}), **source},
            'assets': prepared,
            'review_sheets': review,
        }
        index = staged / 'evidence.json'
        index.write_text(json.dumps(manifest, indent=2, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')
        output.mkdir()
        for path in staged.iterdir():
            if path != index:
                path.rename(output / path.name)
        index.rename(output / index.name)
    return manifest
