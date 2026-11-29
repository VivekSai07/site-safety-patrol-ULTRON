from contextlib import closing
import hashlib
import json
from pathlib import Path
import sqlite3
import struct
from tempfile import TemporaryDirectory
import unittest

try:
    import numpy
    from PIL import Image, ImageDraw, ImageFilter
except ImportError:
    Image = None

from ultron.inspection_workflow.evidence import prepare_recording


START = 1_700_000_000_000_000_000
TOPIC = '/camera/color/image_raw'


def _cdr_image(image, *, step_padding=0, encoding='bgr8', stamp=0):
    payload = bytearray()

    def pack(fmt, *values):
        if fmt != 'B':
            payload.extend(b'\x00' * (-len(payload) % 4))
        payload.extend(struct.pack('<' + fmt, *values))

    def string(value):
        encoded = value.encode() + b'\x00'
        pack('I', len(encoded))
        payload.extend(encoded)

    pack('iI', 1_700_000_000, stamp)
    string('camera_color_optical_frame')
    pack('II', image.height, image.width)
    string(encoding)
    pack('B', 0)
    pack('I', 3 * image.width + step_padding)
    pack('I', (3 * image.width + step_padding) * image.height)
    raw = image.tobytes('raw', 'BGR' if encoding == 'bgr8' else 'RGB')
    stride = 3 * image.width
    for row in range(image.height):
        payload.extend(raw[row * stride:(row + 1) * stride])
        payload.extend(b'\xff' * step_padding)
    return b'\x00\x01\x00\x00' + payload


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _photo(background=(180, 65, 35)):
    photo = Image.new('RGB', (96, 64), background)
    draw = ImageDraw.Draw(photo)
    for x in range(20, 48, 6):
        draw.rectangle((x, 12, x + 2, 42), fill=(30, 85, 160))
    return photo


@unittest.skipUnless(Image is not None, 'Pillow and NumPy are inspection extras')
class PrepareRecordingTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.database = self.root / 'camera #1.db3'
        self.catalog = {
            'rgb_topic': TOPIC,
            'assets': [{
                'asset_id': 'LAD-001',
                'description': 'Red ladder in the recorded camera view',
                'seeds': [{
                    'time_s': 0.2,
                    'target_box_xyxy': [12, 6, 56, 52],
                    'regions': {
                        'sprossen': [18, 10, 50, 44],
                        'identity': [18, 10, 50, 44],
                    },
                }],
            }],
        }
        self.asset = self.catalog['assets'][0]
        self.seed = self.asset['seeds'][0]
        self.output = self.root / 'prepared'

    def _record(self, frames):
        with closing(sqlite3.connect(self.database)) as db, db:
            db.executescript('''
                CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT,
                                    serialization_format TEXT);
                CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER,
                                      timestamp INTEGER, data BLOB);
                CREATE INDEX timestamp_idx ON messages(timestamp);
            ''')
            db.execute('INSERT INTO topics VALUES (1, ?, ?, ?)',
                       (TOPIC, 'sensor_msgs/msg/Image', 'cdr'))
            db.executemany('INSERT INTO messages VALUES (?, 1, ?, ?)', frames)

    def test_ranks_local_detail_and_exports_original_pixels_with_provenance(self):
        photo = _photo()
        blurred = photo.filter(ImageFilter.GaussianBlur(4))
        # Add irrelevant sharp edges outside the reviewed ladder target.
        draw = ImageDraw.Draw(blurred)
        for x in range(65, 96, 2):
            draw.line((x, 0, x, 63), fill='white')
        sharp_cdr = _cdr_image(photo, step_padding=7, stamp=300_000_000)
        self._record([
            (1, START, _cdr_image(photo)),
            (2, START + 200_000_000, _cdr_image(blurred)),
            (3, START + 300_000_000, sharp_cdr),
        ])
        self.catalog['recording_start_ns'] = START + 50_000_000
        before = _sha(self.database.read_bytes())
        catalog_path = self.root / 'catalog.json'
        catalog_path.write_text(json.dumps(self.catalog))

        result = prepare_recording(self.database, catalog_path, self.output, window_s=0.1,
                                   crop_margin=0, crop_side=None)

        self.assertEqual(before, _sha(self.database.read_bytes()))
        self.assertEqual(result['source']['catalog_sha256'], _sha(catalog_path.read_bytes()))
        self.assertEqual(result, json.loads((self.output / 'evidence.json').read_text()))
        asset = result['assets'][0]
        overview, crop = asset['views']
        self.assertEqual(overview['kind'], 'overview')
        self.assertEqual(crop['kind'], 'crop')
        self.assertEqual(overview['source_box_xyxy'], [0, 0, 96, 64])
        self.assertEqual(crop['source_box_xyxy'], [18, 10, 50, 44])
        for view, size in [(overview, (96, 64)), (crop, (32, 34))]:
            self.assertEqual(view['target_box_xyxy'], [12, 6, 56, 52])
            self.assertEqual(view['source_message_id'], 3)
            self.assertEqual(view['source_timestamp_ns'], START + 300_000_000)
            self.assertEqual(view['source_cdr_sha256'], _sha(sharp_cdr))
            self.assertGreater(view['quality']['sharpness'], 0)
            path = self.output / view['path']
            self.assertEqual(view['sha256'], _sha(path.read_bytes()))
            with Image.open(path) as exported:
                self.assertEqual(exported.size, size)
                red, _, blue = exported.getpixel((0, 0))
                self.assertGreater(red, 150)
                self.assertLess(blue, 60)
        self.assertEqual(asset['sections']['sprossen'], [crop['image_id'], overview['image_id']])
        self.assertEqual(asset['sections']['fuesse'], [overview['image_id']])
        self.assertIn('fuesse', asset['context_only'])
        self.assertNotIn('sprossen', asset['context_only'])
        self.assertEqual(asset['identity'], [crop['image_id'], overview['image_id']])
        self.assertEqual(asset['label'], [])
        self.assertEqual(set(crop['sections']), {'sprossen', 'identity'})
        self.assertEqual(crop['visibility'], 'unverified_candidate')
        for path in result['review_sheets']:
            with Image.open(self.output / path) as sheet:
                sheet.verify()
        self.assertTrue(result['review_sheets'])

    def test_deduplicates_matching_pixels_from_different_messages(self):
        photo = _photo()
        second_view = _photo((100, 160, 90))
        self._record([
            (1, START, _cdr_image(photo)),
            (2, START + 400_000_000, _cdr_image(photo, stamp=400_000_000)),
            (3, START + 800_000_000, _cdr_image(second_view, stamp=800_000_000)),
        ])
        self.asset['seeds'] = [
            dict(self.seed, time_s=0, regions={'sprossen': [18, 10, 50, 44]}),
            dict(self.seed, time_s=0.4, regions={'identity': [18, 10, 50, 44]}),
            dict(self.seed, time_s=0.8, regions={'sprossen': [18, 10, 50, 44]}),
        ]

        asset = prepare_recording(self.database, self.catalog, self.output, window_s=0)['assets'][0]

        self.assertEqual(len(asset['views']), 4)
        self.assertEqual(len({v['sha256'] for v in asset['views']}), 4)
        self.assertEqual(len(asset['sections']['sprossen']), 4)
        first_overview, first_crop = asset['views'][:2]
        self.assertEqual(asset['identity'][:2], [first_crop['image_id'], first_overview['image_id']])
        self.assertEqual({asset['views'][2]['image_id']}, set(asset['identity'][2:]))
        self.assertEqual(set(first_crop['sections']), {'sprossen', 'identity'})
        self.assertEqual(asset['seed_reviews'][1]['source_timestamp_ns'], START + 400_000_000)
        self.assertEqual([v['source_message_id'] for v in asset['views']], [1, 1, 3, 3])

    def test_rejects_invalid_asset_paths_and_crop_coordinates(self):
        self._record([(1, START, _cdr_image(_photo()))])
        invalid = [
            ('asset', '../escape', 'asset_id'),
            ('asset', '..', 'asset_id'),
            ('asset', 'nested\\path', 'asset_id'),
            ('target', [0, 0, 101, 64], 'outside frame'),
            ('crop', [50, 10, 18, 44], 'box'),
            ('crop', [0, 10, 50, 44], 'outside target'),
            ('crop', [18.5, 10, 50, 44], 'box'),
            ('section', 'invented_component', 'section'),
        ]
        self.seed['time_s'] = 0
        for kind, value, message in invalid:
            with self.subTest(kind=kind, value=value):
                catalog = json.loads(json.dumps(self.catalog))
                asset = catalog['assets'][0]
                seed = asset['seeds'][0]
                if kind == 'asset':
                    asset['asset_id'] = value
                elif kind == 'target':
                    seed['target_box_xyxy'] = value
                elif kind == 'crop':
                    seed['regions']['sprossen'] = value
                else:
                    seed['regions'][value] = seed['regions'].pop('sprossen')

                with self.assertRaisesRegex(ValueError, message):
                    prepare_recording(self.database, catalog, self.output)

                self.assertFalse(self.output.exists())

        self.assertFalse((self.root / 'escape').exists())

    def test_small_crops_keep_context_and_are_enlarged_with_traceable_geometry(self):
        self._record([(1, START, _cdr_image(_photo()))])
        self.seed['time_s'] = 0

        asset = prepare_recording(self.database, self.catalog, self.output, window_s=0)['assets'][0]

        crop = asset['views'][1]
        self.assertEqual(crop['region_box_xyxy'], [18, 10, 50, 44])
        self.assertEqual(crop['source_box_xyxy'], [10, 2, 58, 52])
        self.assertEqual(crop['scale'], 6)
        self.assertEqual(crop['image_size'], [288, 300])
        with Image.open(self.output / crop['path']) as exported:
            self.assertEqual(list(exported.size), crop['image_size'])
        self.assertEqual(asset['views'][0]['scale'], 1)

    def test_one_request_keeps_the_sharpest_crops_and_only_their_overviews(self):
        colours = [(180, 65, 35), (100, 160, 90), (60, 60, 200), (200, 200, 40), (150, 40, 150),
                   (40, 170, 170), (220, 120, 30)]
        self._record([(n + 1, START + n * 1_000_000_000, _cdr_image(_photo(colour), stamp=n))
                      for n, colour in enumerate(colours)])
        self.asset['seeds'] = [dict(self.seed, time_s=n, regions={'sprossen': [18, 10, 50, 44]})
                               for n in range(len(colours))]

        asset = prepare_recording(self.database, self.catalog, self.output, window_s=0)['assets'][0]

        route = asset['sections']['sprossen']
        views = {view['image_id']: view for view in asset['views']}
        crops = [name for name in route if views[name]['kind'] == 'crop']
        self.assertEqual(len(route), 8)
        self.assertEqual(len(crops), 6)
        dropped = min((view for view in asset['views'] if view['kind'] == 'crop'),
                      key=lambda view: view['quality']['score'])
        self.assertNotIn(dropped['image_id'], route)
        self.assertLessEqual({views[name]['source_message_id'] for name in route if name not in crops},
                             {views[name]['source_message_id'] for name in crops})

    def test_dark_or_tiny_regions_leave_an_explicit_gap(self):
        self._record([
            (1, START, _cdr_image(Image.new('RGB', (96, 64), 'black'))),
            (2, START + 100_000_000, _cdr_image(_photo())),
        ])
        self.seed['time_s'] = 0
        self.seed['regions'] = {'label': [20, 12, 23, 15]}

        asset = prepare_recording(self.database, self.catalog, self.output)['assets'][0]

        views = asset['views']
        self.assertEqual(len(views), 1)
        self.assertEqual(views[0]['source_message_id'], 2)
        self.assertEqual(asset['label'], [])
        self.assertIn('too small', asset['seed_reviews'][0]['region_gaps']['label'])

    def test_each_reviewed_window_honors_the_candidate_cap(self):
        blurred = _photo().filter(ImageFilter.GaussianBlur(4))
        self._record([
            (n + 1, START + n * 100_000_000, _cdr_image(_photo() if n == 2 else blurred))
            for n in range(5)
        ])

        asset = prepare_recording(self.database, self.catalog, self.output,
                                  candidates_per_seed=3)['assets'][0]

        review = asset['seed_reviews'][0]
        self.assertEqual(review['window_frames'], 5)
        self.assertEqual(review['ranked_frames'], 3)
        self.assertEqual(asset['views'][0]['source_message_id'], 3)

    def test_a_seed_window_pins_boxes_to_the_reviewed_frame(self):
        blurred = _photo().filter(ImageFilter.GaussianBlur(4))
        self._record([(1, START, _cdr_image(blurred)),
                      (2, START + 100_000_000, _cdr_image(_photo()))])
        self.seed.update(time_s=0, window_s=0.01)

        asset = prepare_recording(self.database, self.catalog, self.output, window_s=0.4)['assets'][0]

        self.assertEqual(asset['seed_reviews'][0]['window_frames'], 1)
        self.assertEqual(asset['views'][0]['source_message_id'], 1)

    def test_staging_refuses_to_overwrite_a_previous_output(self):
        self._record([(1, START, _cdr_image(_photo()))])
        self.output.mkdir()
        prior = self.output / 'evidence.json'
        prior.write_text('prior manifest')

        with self.assertRaises(FileExistsError):
            prepare_recording(self.database, self.catalog, self.output)

        self.assertEqual(prior.read_text(), 'prior manifest')
