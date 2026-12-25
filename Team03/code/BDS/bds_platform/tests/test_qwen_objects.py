import ast
import copy
import json
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import qwen_objects as O
from judge import QwenJudge, GUIDANCE


def fixture(n=31):
    rows, features = [], []
    for i in range(n):
        rows.append({'source_frame_index_zero_based': 100+i, 'timestamp_s': i/10,
                     'scene_id': 0, 'scene_change_suspected': False,
                     'pitcher': {'track_id': 1, 'bbox': [0, 0, 100, 200]},
                     'ball_detections': [], 'glove_detections': [], 'rubber_detections': [],
                     'foot_rubber': {'quality_ok': False}})
        features.append({'frame': 100+i, 'time_s': i/10,
                         'foot_contact': {'left_gap_body_heights': None, 'right_gap_body_heights': None},
                         'ball_separation_candidate': []})
    measured = {'features': features, 'time_unit': 'encoded_second', 'config': {'max_gap_seconds': .15}}
    phase = {'episodes': [{'join': 0, 'close_end': 4, 'posture': {'main_action_start': 5},
                           'readiness': {'first_ready': 0}}]}
    return rows, measured, phase


class ObjectContextTests(unittest.TestCase):
    def test_no_detections_are_not_no_throw_or_no_contact(self):
        rows, m, phase = fixture()
        out = O.build(rows, m, phase)
        e = out['episodes'][0]
        self.assertEqual(e['release_window']['status'], 'not_observed_in_complete_window')
        self.assertEqual(e['rubber_window']['quality_status'], 'insufficient')
        self.assertIsNone(e['rubber_window']['left_gap_body_heights'])
        self.assertFalse(out['physical_contact_verified'])
        self.assertNotIn('balk', out)
        self.assertNotIn('clauses', out)

    def test_release_uses_source_frame_ids_and_wrist_side(self):
        rows, m, phase = fixture()
        m['features'][7]['ball_separation_candidate'] = [{'side': 'right', 'later_frame': 109}]
        rows[7]['ball_detections'] = [{'confidence': .81, 'bbox': [1, 1, 3, 3]}]
        out = O.build(rows, m, phase)
        hit = out['episodes'][0]['release_window']['candidates'][0]
        self.assertEqual(hit, {'frame': 107, 'time_s': .7, 'wrist_side': 'right', 'later_frame': 109,
                              'method': 'legacy_untracked_wrist_ball_proximity', 'throw_or_drop_confirmed': False})
        self.assertEqual(out['episodes'][0]['release_window']['status'], 'candidate_observed')
        self.assertEqual(out['coverage']['ball']['detected_frames'], 1)

    def test_short_window_is_unknown_not_complete_absence(self):
        rows, m, phase = fixture(10)
        self.assertEqual(O.build(rows, m, phase)['episodes'][0]['release_window']['status'], 'window_incomplete')

    def test_scene_change_breaks_release_observation(self):
        rows, m, phase = fixture()
        rows[8]['scene_change_suspected'] = True
        out = O.build(rows, m, phase)
        self.assertFalse(out['episodes'][0]['release_window']['continuous_pitcher_window'])
        self.assertEqual(out['episodes'][0]['release_window']['status'], 'window_incomplete')

    def test_frame_gap_breaks_rubber_run(self):
        rows, m, phase = fixture()
        for i in range(6):
            rows[i]['foot_rubber'] = {'quality_ok': True, 'rubber_candidate': {'confidence': .9}}
            m['features'][i]['foot_contact'] = {'left_gap_body_heights': .06, 'right_gap_body_heights': .08}
        for i in range(2, len(rows)):
            rows[i]['source_frame_index_zero_based'] += 3
            m['features'][i]['frame'] += 3
        runs = O.build(rows, m, phase)['episodes'][0]['rubber_window']['both_feet_gap_ge_separate_margin_runs']
        self.assertEqual(len(runs), 1)
        self.assertEqual(runs[0]['frames'], 4)
        self.assertEqual(runs[0]['start']['frame'], 105)

    def test_bad_rubber_quality_cannot_supply_gap(self):
        rows, m, phase = fixture()
        for f in m['features']:
            f['foot_contact'] = {'left_gap_body_heights': .8, 'right_gap_body_heights': .8}
        rub = O.build(rows, m, phase)['episodes'][0]['rubber_window']
        self.assertEqual(rub['both_feet_measured_frames'], 0)
        self.assertEqual(rub['both_feet_gap_ge_separate_margin_runs'], [])

    def test_unknown_fps_never_generates_seconds(self):
        rows, m, phase = fixture()
        m['time_unit'] = 'source_frame'
        for r in rows: r['timestamp_s'] = None
        out = O.build(rows, m, phase)
        self.assertEqual(out['episodes'][0]['release_window']['status'], 'timing_unavailable')

    def test_invalid_alignment_fails(self):
        rows, m, phase = fixture()
        m['features'][0]['frame'] += 1
        with self.assertRaisesRegex(ValueError, 'different frame IDs'):
            O.build(rows, m, phase)

    def test_no_pitcher_denominator_is_null(self):
        rows, m, phase = fixture()
        for r in rows: r['pitcher'] = None
        out = O.build(rows, m, {'episodes': []})
        self.assertIsNone(out['coverage']['ball']['ratio'])

    def test_augmentation_does_not_change_original_or_images(self):
        rows, m, phase = fixture()
        packet = {'id': 'clip', 'images': [{'path': 'frame.jpg'}] * 13,
                  'measurements': {'anchors': [{'frame': 100, 'foot_contact': {'state': 'unknown'}}]}}
        original = copy.deepcopy(packet)
        out = O.augment(packet, rows, m, phase)
        self.assertEqual(packet, original)
        self.assertEqual(out['images'], packet['images'])
        self.assertIn('object_observations', out['measurements'])
        json.dumps(out, allow_nan=False)

    def test_bounded_payload_reports_omissions(self):
        rows, m, phase = fixture()
        phase['episodes'] *= 7
        for f in m['features']: f['ball_separation_candidate'] = [{'side': 'left', 'later_frame': 130}]
        out = O.build(rows, m, phase)
        self.assertEqual(len(out['episodes']), 4)
        self.assertEqual(out['episodes_omitted'], 3)
        self.assertEqual(len(out['release_candidates']), 8)
        self.assertEqual(out['release_candidates_omitted'], 23)

    def test_prompt_serializes_objects_and_restores_rule_global(self):
        # Use the real Judge prompt path without loading Qwen or requiring CUDA.
        original_module = sys.modules.get('measurements')
        sys.modules['measurements'] = types.SimpleNamespace(RULE_TEXT='0.1초는 실험용 저동작 검출 기준')
        q = types.SimpleNamespace(RULE_TEXT='original global')
        judge = QwenJudge.__new__(QwenJudge)
        judge.Q, judge.instruction = q, 'full'
        judge.rule_patch = ('0.1초는 실험용 저동작 검출 기준', '0.2초는 실험용 저동작 검출 기준')
        judge._orig = lambda p: '답은 JSON {"balk": true} 또는 {"balk": false}만 출력하세요. ' + q.RULE_TEXT + json.dumps(p['measurements'], ensure_ascii=False)
        rows, m, phase = fixture()
        packet = O.augment({'measurements': {}, 'images': []}, rows, m, phase)
        try:
            text = judge._prompt(packet)
            self.assertIn('object_observations', text)
            self.assertIn('rubber_window', text)
            self.assertIn('release_window', text)
            self.assertIn('0.2초는', text)
            self.assertTrue(text.startswith(GUIDANCE))
            self.assertEqual(q.RULE_TEXT, 'original global')
        finally:
            if original_module is None: sys.modules.pop('measurements', None)
            else: sys.modules['measurements'] = original_module


if __name__ == '__main__':
    unittest.main()
