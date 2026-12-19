"""Use the audited layout exporter for the tape-camera 24-print version."""
import sys
import json
from pathlib import Path
import build_arrival_layouts as layout

PRINT = Path(__file__).resolve().parents[1]
if __name__ == '__main__':
    layout.OUT = PRINT / 'arrival-fit-tape-camera'
    sys.argv = [__file__, '--manifest', str(PRINT.parent / 'cad/prototypes/arrival-fit-tape-camera/print-manifest.json')]
    layout.main()
    readme = layout.OUT / 'README.md'
    text = readme.read_text()
    text = text.replace('# 도착 부품 반영 후보 출력 배치', '# 최신 로봇 출력 후보 — 카메라 테이프 방식')
    text += '\n[이번 버전의 CAD·조립 변경](../../cad/prototypes/arrival-fit-tape-camera/README.md)을 함께 읽으세요. 카메라 테이프용 상판3개를 포함한24개 세트입니다. 이전 버전 상판과 혼용하지 않습니다.\n'
    readme.write_text(text)
    manifest = json.loads((layout.OUT / 'manifest.json').read_text())
    manifest['wrapper_sha256'] = layout.sha(Path(__file__))
    manifest['wrapper'] = str(Path(__file__).relative_to(PRINT))
    for row in manifest['files']:
        row['sha256'] = layout.sha(layout.OUT / row['file'])
    (layout.OUT / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
