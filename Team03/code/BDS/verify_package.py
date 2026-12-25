"""Verify the bundled file manifest before first use (no packages required)."""
import hashlib,json
from pathlib import Path

root=Path(__file__).resolve().parent
manifest=json.loads((root/'SHA256SUMS.json').read_text(encoding='utf-8'))
bad=[]
for rel,expected in manifest.items():
 p=root/rel
 if not p.is_file():bad.append((rel,'missing'));continue
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 if h.hexdigest()!=expected:bad.append((rel,'changed'))
if bad:raise SystemExit('\n'.join(str(x) for x in bad))
print(f'Package integrity verified: {len(manifest)} files.')
