"""CPU-only diagnostic from one existing job. Does not alter old results."""
import argparse
import json
from pathlib import Path
import b07_rules
import b01_rules
import no_ball_b01


def run(job):
    job=Path(job)
    rows=[json.loads(line) for line in (job/'cv_cache/clip/observations.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    measured=json.loads((job/'packets/clip/measurements_full.json').read_text(encoding='utf-8'))
    cfg=json.loads((Path(__file__).parent/'config.json').read_text(encoding='utf-8'))
    b07=b07_rules.evaluate(rows,measured['features'],cfg.get('b07_rules'))
    b01=b01_rules.evaluate(rows,measured['features'],b07,cfg.get('b01_rules'))
    phase=json.loads((job/'packets/clip/phase_analysis.json').read_text(encoding='utf-8'))
    b01=no_ball_b01.apply(rows,phase,b07,b01,{**(cfg.get('b01_rules') or {}),'no_ball_enabled':False})
    result=dict(b01=b01,b07=b07,qwen_rerun=False,old_job_modified=False)
    # Report to stdout only: redirect to a new file if desired.
    print(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--job',required=True)
    run(ap.parse_args().job)
