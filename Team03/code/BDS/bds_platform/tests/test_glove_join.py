import copy
import json
import os
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CODE = Path(os.environ.get('BDS_TEST_CODE', ROOT.parent/'실험'/'BDS_Lab_CInput_20261206'))
sys.path.insert(0, str(CODE)); sys.path.insert(0, str(ROOT))
import measurements as M
import phase_core as P
import glove_join as G


def fixture(n=50, joined_at=5):
    rows = []
    for i in range(n):
        points = dict(left_shoulder=[400,250], right_shoulder=[600,250], left_hip=[420,600], right_hip=[580,600],
            left_elbow=[350,420], right_elbow=[650,420], left_wrist=[440,500], right_wrist=[850 if i<joined_at else 575,500],
            left_knee=[430,740], right_knee=[570,740], left_ankle=[430,900], right_ankle=[570,900],
            left_heel=[430,915], right_heel=[570,915], left_big_toe=[450,920], right_big_toe=[590,920])
        if i >= 40:
            points['right_knee'] = [570,620]; points['right_ankle'] = [570,760]
        rows.append(dict(source_frame_index_zero_based=i, timestamp_s=i/30, scene_id=0, scene_change_suspected=False,
            pitcher=dict(bbox=[250,0,950,1000], track_id=1, keypoints=[dict(name=k,xy_pixels=v,confidence=.9,observed=True) for k,v in points.items()]),
            glove_detections=[dict(bbox=[430,400,580,550],confidence=.9)], ball_detections=[], foot_rubber={}))
    return rows


def erase(rows, start, end, names):
    for r in rows[start:end]:
        for k in r['pitcher']['keypoints']:
            if k['name'] in names: k['confidence']=.1; k['observed']=False


def measured(rows):
    return G.enrich(rows, M.measure(rows, {'min_low_seconds':.2}))


class GloveJoinTests(unittest.TestCase):
    def test_glove_rescues_large_wrist_gap_without_altering_motion(self):
        rows = fixture(); original = copy.deepcopy(rows); before = M.measure(rows, {'min_low_seconds':.2}); after=G.enrich(rows,copy.deepcopy(before))
        self.assertGreater(after['features'][15]['hand_gap'], .12)
        self.assertEqual(after['features'][15]['hand_join']['state'], 'CLOSE')
        self.assertEqual(after['features'][15]['hand_join']['method'], 'glove_opposite_wrist')
        for a,b in zip(before['features'],after['features']):
            self.assertEqual(a,{k:v for k,v in b.items() if k!='hand_join'})
        self.assertEqual(rows, original)

    def test_glove_alone_does_not_close_hands(self):
        rows=fixture(joined_at=100); m=measured(rows)
        self.assertFalse(any(f['hand_join']['state']=='CLOSE' for f in m['features']))

    def test_missing_both_wrists_at_start_stays_unknown(self):
        rows=fixture();erase(rows,0,50,['left_wrist','right_wrist'])
        self.assertEqual(set(f['hand_join']['state'] for f in measured(rows)['features']), {'UNKNOWN'})

    def test_unrelated_glove_outside_pitcher_rejected(self):
        rows=fixture()
        for r in rows:r['glove_detections'][0]['bbox']=[0,10,100,100]
        self.assertEqual(measured(rows)['hand_join_summary']['glove_close_frames'],0)

    def test_low_confidence_or_oversized_glove_rejected(self):
        for what in ('confidence','bbox'):
            rows=fixture()
            for r in rows:r['glove_detections'][0][what]=.1 if what=='confidence' else [250,100,900,850]
            self.assertEqual(measured(rows)['hand_join_summary']['glove_close_frames'],0)

    def test_two_nearby_gloves_not_arbitrarily_assigned(self):
        rows=fixture()
        for r in rows:r['glove_detections'].append(dict(bbox=[432,400,582,550],confidence=.85))
        self.assertEqual(measured(rows)['hand_join_summary']['glove_close_frames'],0)

    def test_missing_gloved_wrist_with_known_side_uses_real_opposite_wrist(self):
        rows=fixture();erase(rows,10,35,['left_wrist']);m=measured(rows)
        self.assertEqual(m['features'][25]['hand_join']['state'],'CLOSE')
        self.assertIsNone(m['features'][25]['hand_gap'])
        self.assertIsNone(m['features'][25]['group_speed']['arms'])
        self.assertFalse(m['features'][25]['low_motion_candidate'])
        cue=G.body_cue(rows[25],m['features'][25],P.DEFAULTS,.6,P.body_cue)
        self.assertTrue(cue['eligible'])

    def test_short_occlusion_bounded_not_stop_evidence(self):
        rows=fixture();erase(rows,10,25,['right_wrist']);m=measured(rows)
        self.assertEqual(m['features'][10]['hand_join']['state'],'HOLD')
        self.assertEqual(m['features'][14]['hand_join']['state'],'UNKNOWN')
        self.assertFalse(m['features'][10]['low_motion_candidate'])
        self.assertIsNone(G.body_cue(rows[10],m['features'][10],P.DEFAULTS,.6,P.body_cue)['eligible'])

    def test_hold_does_not_bridge_scene_or_track_or_time_gap(self):
        for key in ('scene','track','gap'):
            rows=fixture();erase(rows,10,25,['right_wrist'])
            for r in rows[10:]:
                if key=='scene':r['scene_id']=1
                elif key=='track':r['pitcher']['track_id']=2
                else:r['timestamp_s']+=1
            self.assertEqual(measured(rows)['features'][10]['hand_join']['state'],'UNKNOWN')

    def test_unknown_fps_disables_occlusion_hold(self):
        rows=fixture();erase(rows,10,25,['right_wrist'])
        for r in rows:r['timestamp_s']=None
        self.assertEqual(measured(rows)['features'][10]['hand_join']['state'],'UNKNOWN')

    def test_hand_proximity_below_abdomen_not_ready(self):
        rows=fixture()
        for r in rows:
            r['glove_detections'][0]['bbox']=[430,750,580,900]
            for k in r['pitcher']['keypoints']:
                if k['name'].endswith('wrist'):k['xy_pixels'][1]=850
        m=measured(rows)
        self.assertEqual(m['features'][15]['hand_join']['state'],'CLOSE')
        self.assertFalse(G.body_cue(rows[15],m['features'][15],P.DEFAULTS,.6,P.body_cue)['eligible'])

    def test_invalid_alignment_rejected(self):
        rows=fixture();m=M.measure(rows);m['features'][0]['frame']=99
        with self.assertRaises(ValueError):G.enrich(rows,m)

    def test_bent_trunk_not_body_ready_even_with_glove_join(self):
        rows=fixture()
        for r in rows:
            for k in r['pitcher']['keypoints']:
                if k['name'].endswith('shoulder'):k['xy_pixels'][0]-=220
        m=measured(rows)
        cue=G.body_cue(rows[15],m['features'][15],P.DEFAULTS,.6,P.body_cue)
        self.assertFalse(cue['eligible'])
        self.assertEqual(cue['reason'],'bent_trunk_candidate')

    def test_raw_wrist_path_without_gloves_preserved(self):
        rows=fixture()
        for r in rows:
            r['glove_detections']=[]
            if r['source_frame_index_zero_based']>=5:
                next(p for p in r['pitcher']['keypoints'] if p['name']=='right_wrist')['xy_pixels']=[480,500]
        raw=M.measure(rows);m=G.enrich(rows,copy.deepcopy(raw))
        self.assertEqual(P.hand_episodes(rows,raw,P.DEFAULTS),G.hand_episodes(rows,m,P.DEFAULTS,P.blocks))

    def test_end_to_end_phase_summary_contains_glove_evidence(self):
        # Use the real shared modules, no Qwen or detector required.
        import c_features as C
        old={k:getattr(C,k) for k in ('measure','analyse','new_measurements','code_hash')}
        old_phase={k:getattr(P,k) for k in ('hand_episodes','readiness')}
        rows=fixture();before=P.analyse(rows,M.measure(rows,{'min_low_seconds':.2}));old_hash=C.code_hash()
        try:
            G.install(C,P);m=C.measure(rows,{'min_low_seconds':.2});phase=C.analyse(rows,m)
            self.assertEqual(len(before['episodes']),0)
            self.assertGreater(len(phase['episodes']),0)
            self.assertEqual(phase['episodes'][0]['join'],5)
            self.assertEqual(phase['episodes'][0]['readiness']['first_ready'],5)
            self.assertTrue(phase['gated_low_motion_runs'])
            self.assertTrue(all(r['duration_encoded_s']>=.2 for r in phase['gated_low_motion_runs']))
            summary=C.new_measurements(rows,m,phase,[(15,'test')])
            self.assertEqual(summary['anchors'][0]['hand_join']['method'],'glove_opposite_wrist')
            self.assertTrue(summary['anchors'][0]['hands_close_candidate'])
            self.assertNotEqual(C.code_hash(),old_hash)
            json.dumps(summary,allow_nan=False)
        finally:
            for k,v in old.items():setattr(C,k,v)
            for k,v in old_phase.items():setattr(P,k,v)
            C._glove_join_installed=False

    def test_packet_builder_child_process_writes_13_images_and_reuses_new_cache(self):
        import subprocess, tempfile
        import cv2
        import numpy as np
        with tempfile.TemporaryDirectory(prefix='bds_glove_packet_') as tmp:
            job=Path(tmp); (job/'data/media').mkdir(parents=True); (job/'cv_cache/clip').mkdir(parents=True)
            video=job/'data/media/clip.mp4'
            writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'mp4v'),30,(1000,1000))
            self.assertTrue(writer.isOpened())
            for i in range(50):
                frame=np.full((1000,1000,3),200,dtype=np.uint8)
                cv2.putText(frame,f'Synthetic frame {i}',(300,400),cv2.FONT_HERSHEY_SIMPLEX,1,(20,20,20),2)
                writer.write(frame)
            writer.release()
            obs=job/'cv_cache/clip/observations.jsonl'
            original='\n'.join(json.dumps(r) for r in fixture())+'\n';obs.write_text(original,encoding='utf-8')
            cmd=[sys.executable,str(ROOT/'build_packet_job.py'),'--code',str(CODE),'--job',str(job),'--measurements','{"min_low_seconds":0.2}']
            first=subprocess.run(cmd,capture_output=True,text=True,encoding='utf-8')
            self.assertEqual(first.returncode,0,first.stderr)
            packet_path=job/'packets/clip/packet.json';data=packet_path.read_bytes();p=json.loads(data)
            self.assertEqual(len(p['images']),13)
            self.assertGreater(p['measurements']['hand_join_evidence']['glove_close_frames'],0)
            self.assertEqual(p['measurements']['ball_sequence']['status'],'UNKNOWN')
            self.assertEqual(p['measurements']['thresholds']['min_low_seconds'],.2)
            for im in p['images']:self.assertTrue((job/'packets'/im['path']).is_file())
            second=subprocess.run(cmd,capture_output=True,text=True,encoding='utf-8')
            self.assertEqual(second.returncode,0,second.stderr)
            self.assertEqual(packet_path.read_bytes(),data)
            self.assertEqual(obs.read_text(encoding='utf-8'),original)


if __name__=='__main__':unittest.main()
