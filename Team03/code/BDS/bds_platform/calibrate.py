"""새 모델의 경계값 정하기: 검증 41건의 p_balk 분포를 계산해 보여준다 (model.json은 고치지 않음).

python calibrate.py --model models/<이름> --work <입력 묶음이 있는 work 폴더>
- work 폴더의 packets/ 는 모델의 phase(A/B)와 같은 설정으로 만든 것이어야 함
  (원래 본학습3 work 폴더 = A 설정. B 설정 모델이면 B 설정으로 만든 work 폴더 필요)
"""
import argparse, json, sys
from pathlib import Path
import pipeline as P
from judge import QwenJudge

ap = argparse.ArgumentParser(); ap.add_argument('--model', required=True); ap.add_argument('--work', required=True)
a = ap.parse_args()
mdir = Path(a.model); m = json.loads((mdir / 'model.json').read_text(encoding='utf-8')); m['id'] = mdir.name; m['dir'] = str(mdir)
work = Path(a.work)
val = [json.loads(l) for l in (work / 'data' / 'metadata' / 'val.jsonl').read_text(encoding='utf-8').splitlines() if l.strip()]
packets = {p['id']: p for p in json.loads((work / 'packets' / 'packets.json').read_text(encoding='utf-8'))}
judge = QwenJudge(m, P.CODE, P.DATA_CFG['settings'])
rows = []
for n, r in enumerate(val, 1):
    p = judge.p_balk(packets[r['id']], work / 'packets'); rows.append((r['binary_target'] == 'BALK', p, r['id']))
    print(f"{n}/{len(val)} {r['id']} {'보크' if rows[-1][0] else '정상'} p={p:.3f}", flush=True)
b = sorted(p for t, p, _ in rows if t); nb = sorted(p for t, p, _ in rows if not t)
print('보크 p:', [round(x, 3) for x in b]); print('정상 p 상위 10:', [round(x, 3) for x in nb[-10:]])
print('정상 최대', round(max(nb), 3), '→ 보크 경계는 이 값보다 크게, 의심 경계는 0.5 근처에서 정하면 됨')
(mdir / 'calibration_val41.json').write_text(json.dumps([dict(id=i, balk=t, p=p) for t, p, i in rows], ensure_ascii=False, indent=1), encoding='utf-8')
