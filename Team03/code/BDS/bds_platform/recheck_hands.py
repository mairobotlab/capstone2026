"""Replay cached observations on CPU; compare hand joins without detector/Qwen inference."""
import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--observations', required=True)
    ap.add_argument('--code', default='/home/gpu/shared_dir/bds/BDS_Lab_CInput_20261206')
    ap.add_argument('--out', required=True)
    ap.add_argument('--phase', choices=['A','B'], default='B')
    args=ap.parse_args()
    sys.path.insert(0,args.code)
    import measurements as M
    import phase_core as P
    import glove_join as G
    source=Path(args.observations)
    original_bytes=source.read_bytes(); rows=[json.loads(l) for l in original_bytes.decode('utf-8').splitlines() if l.strip()]
    # Apply the same experiment-B entry policy in memory for both sides.
    if args.phase=='B':
        text=Path(P.__file__).read_text(encoding='utf-8')
        old="            if not region['entry_observed']: continue"
        if text.count(old)!=1:raise ValueError('Expected shared phase_core.py entry gate not found')
        exec(compile(text.replace(old,'            pass  # experiment B entry policy'),P.__file__,'exec'),P.__dict__)
    before=M.measure(rows,{'min_low_seconds':.2}); bp=P.analyse(rows,before)
    import copy
    after=G.enrich(rows,copy.deepcopy(before))
    original_body=P.body_cue
    P.hand_episodes=lambda rows,m,cfg:G.hand_episodes(rows,m,cfg,P.blocks)
    P.readiness=lambda rows,m,e,cfg:G.readiness(rows,m,e,cfg,original_body,P._runs)
    after_phase=P.analyse(rows,after)
    def summary(phase):
        return dict(episodes=len(phase['episodes']),
            joins=[rows[e['join']]['source_frame_index_zero_based'] for e in phase['episodes']],
            ready=[rows[e['readiness']['first_ready']]['source_frame_index_zero_based'] if e['readiness']['first_ready'] is not None else None for e in phase['episodes']],
            stops=phase['gated_low_motion_runs'])
    report=dict(version=G.VERSION,observations=str(source.resolve()),rows=len(rows),phase=args.phase,
        before=summary(bp),after=summary(after_phase),hand_evidence=after['hand_join_summary'],
        raw_observations_sha256=hashlib.sha256(original_bytes).hexdigest(),
        detector_rerun=False,qwen_executed=False,clip_accuracy_tested=False)
    out=Path(args.out)
    if out.exists() and any(out.iterdir()):raise ValueError('Use an empty output folder to preserve prior comparisons')
    out.mkdir(parents=True,exist_ok=True)
    for name,obj in [('comparison.json',report),('phase_before.json',bp),('phase_after.json',after_phase)]:
        (out/name).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    with (out/'hand_evidence.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        keys=['frame','time_s','raw_wrist_gap','state','method','glove_side','glove_confidence','opposite_wrist_box_gap','inferred','raw_low_motion_candidate']
        writer=csv.DictWriter(stream,fieldnames=keys);writer.writeheader()
        for f in after['features']:
            cue=f['hand_join']
            writer.writerow(dict(frame=f['frame'],time_s=f['time_s'],raw_low_motion_candidate=f['low_motion_candidate'],
                **{k:cue[k] for k in keys if k not in {'frame','time_s','raw_low_motion_candidate'}}))
    assert source.read_bytes()==original_bytes
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
