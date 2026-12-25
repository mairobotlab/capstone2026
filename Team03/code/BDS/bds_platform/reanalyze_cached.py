"""Queue a cached job on the running server; never start a second GPU model."""
import argparse
import json
import urllib.parse
import urllib.request
import urllib.error
from pathlib import Path

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--server',default='http://127.0.0.1:8000')
    p.add_argument('--list',action='store_true');p.add_argument('--job');p.add_argument('--model',default='C3_key10_motion_sequence_v11')
    a=p.parse_args();url=a.server.rstrip('/')
    try:
        if a.list:
            # Local inventory includes older jobs beyond the web history's last 40.
            for path in sorted((Path(__file__).parent/'jobs').glob('*/status.json'),reverse=True):
                j=json.loads(path.read_text(encoding='utf-8'));print(j['id'],j.get('filename'),j['state'],(j.get('result') or {}).get('tier'))
        elif a.job:
            path='/api/jobs/'+urllib.parse.quote(a.job,safe='')+'/reanalyze?'+urllib.parse.urlencode({'model':a.model})
            with urllib.request.urlopen(urllib.request.Request(url+path,data=b'',method='POST'),timeout=180) as r:print(json.load(r))
        else:p.error('Use --list or --job JOB_ID')
    except urllib.error.HTTPError as e:raise SystemExit(e.read().decode('utf-8'))
