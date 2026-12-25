"""BDS 보크 판정 웹 서버 (표준 라이브러리만 사용 — 학습 환경에 패키지를 새로 설치하지 않음).

실행:  source env_lab.sh   (BDS 코드 폴더에서)
       "$BDS_PYTHON" server.py          → 브라우저에서 http://localhost:8000
"""
import json, mimetypes, re, shutil, sys, time, urllib.parse
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path

import pipeline as P

ROOT = Path(__file__).resolve().parent
STATIC = ROOT / 'static'
RUNNER = P.Runner()
mimetypes.add_type('video/mp4', '.mp4'); mimetypes.add_type('video/webm', '.webm'); mimetypes.add_type('audio/wav', '.wav')
mimetypes.add_type('text/javascript', '.js')


def safe_join(base, rel):
    p = (base / rel).resolve()
    if base.resolve() not in p.parents and p != base.resolve(): raise PermissionError(rel)
    return p


class H(BaseHTTPRequestHandler):
    server_version = 'BDS/1.0'

    def log_message(self, fmt, *args):
        if '/api/jobs/' in (args[0] if args else '') and 'GET' in (args[0] if args else ''): return  # 상태 조회 로그 생략
        sys.stderr.write('%s %s\n' % (time.strftime('%H:%M:%S'), fmt % args))

    def send_json(self, obj, code=200):
        b = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code); self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(b))); self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(b)

    def send_file(self, path, cache=False):
        if not path.is_file(): return self.send_json(dict(error='없음'), 404)
        size = path.stat().st_size; ctype = mimetypes.guess_type(str(path))[0] or 'application/octet-stream'
        rng = self.headers.get('Range'); start, end = 0, size - 1
        m = re.match(r'bytes=(\d*)-(\d*)', rng or '')
        if m and size:
            if m.group(1): start = int(m.group(1))
            if m.group(2): end = min(int(m.group(2)), size - 1)
            elif not m.group(1): start = max(0, size - int(m.group(2) or 0))
            self.send_response(206); self.send_header('Content-Range', f'bytes {start}-{end}/{size}')
        else:
            self.send_response(200)
        self.send_header('Content-Type', ctype); self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Content-Length', str(end - start + 1))
        self.send_header('Cache-Control', 'max-age=3600' if cache else 'no-store'); self.end_headers()
        with path.open('rb') as f:
            f.seek(start); left = end - start + 1
            while left > 0:
                chunk = f.read(min(1 << 20, left))
                if not chunk: break
                try: self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError): return
                left -= len(chunk)

    def do_GET(self):
        u = urllib.parse.urlparse(self.path); path = u.path
        try:
            if path in ('/', '/index.html'): return self.send_file(STATIC / 'index.html')
            if path.startswith('/static/'): return self.send_file(safe_join(STATIC, path[len('/static/'):]), cache=False)
            m = re.match(r'^/api/voice/(balk|suspect)$', path)
            if m:   # make_voice.py로 만든 mp3가 있으면 그것을, 없으면 기본 wav
                mp3 = STATIC / 'audio' / (m.group(1) + '.mp3')
                return self.send_file(mp3 if mp3.is_file() else STATIC / 'audio' / (m.group(1) + '.wav'))
            if path == '/api/models':
                return self.send_json(dict(models=RUNNER.models(), loaded=RUNNER.holder.current_id, state=RUNNER.holder.state,
                                           default=P.CFG.get('default_model')))
            if path == '/api/jobs':
                items = []
                for d in sorted(P.JOBS.iterdir(), reverse=True)[:40]:
                    s = P.Job(d.name).s
                    if not s: continue
                    r = s.get('result') or {}
                    items.append(dict(id=s['id'], filename=s.get('filename'), state=s.get('state'), tier=r.get('tier'),
                                      p_balk=r.get('p_balk'), created=s.get('created'), model=r.get('model')))
                return self.send_json(dict(jobs=items))
            m = re.match(r'^/api/jobs/([\w\-]+)$', path)
            if m:
                j = P.Job(m.group(1))
                return self.send_json(j.s) if j.s else self.send_json(dict(error='없음'), 404)
            m = re.match(r'^/api/jobs/([\w\-]+)/file/(.+)$', path)
            if m: return self.send_file(safe_join(P.JOBS / m.group(1), urllib.parse.unquote(m.group(2))))
            self.send_json(dict(error='없음'), 404)
        except PermissionError:
            self.send_json(dict(error='접근 불가'), 403)

    def do_POST(self):
        u = urllib.parse.urlparse(self.path); q = dict(urllib.parse.parse_qsl(u.query))
        if u.path == '/api/preload':
            RUNNER.preload(q.get('model', '')); return self.send_json(dict(ok=True))
        match=re.fullmatch(r'/api/jobs/([A-Za-z0-9_-]+)/reanalyze',u.path)
        if match:
            model=q.get('model') or P.CFG.get('default_model')
            if not any(m.get('id')==model and m.get('ready') for m in RUNNER.models()):
                return self.send_json(dict(error='사용 가능한 모델을 선택하세요'),400)
            try:
                jid=P.cache_reuse.create(P.JOBS,match.group(1),model)
            except (ValueError,OSError,KeyError) as e:
                return self.send_json(dict(error=str(e)),400)
            RUNNER.submit(jid)
            return self.send_json(dict(id=jid,reused_from=match.group(1),cv_inference_repeated=False))
        if u.path != '/api/jobs': return self.send_json(dict(error='없음'), 404)
        n = int(self.headers.get('Content-Length') or 0)
        if n <= 0: return self.send_json(dict(error='영상이 비어 있음'), 400)
        num = lambda k: float(q[k]) if q.get(k) not in (None, '') else None
        options = dict(model=q.get('model') or P.CFG.get('default_model'), runners=q.get('runners', 'yes'), source=q.get('source', 'broadcast'),
                       posture=q.get('posture', 'unknown'), start=num('start'), end=num('end'))
        job = P.new_job(q.get('name') or 'video.mp4', options)
        with (job.dir / job.s['input_name']).open('wb') as f:
            left = n
            while left > 0:
                chunk = self.rfile.read(min(1 << 20, left))
                if not chunk: break
                f.write(chunk); left -= len(chunk)
        RUNNER.submit(job.id)
        self.send_json(dict(id=job.id))


if __name__ == '__main__':
    host, port = P.CFG.get('host', '0.0.0.0'), int(P.CFG.get('port', 8000))
    if P.CFG.get('default_model'): RUNNER.preload(P.CFG['default_model'])
    print(f'BDS 서버: http://localhost:{port}  (같은 네트워크의 다른 컴퓨터는 http://<이 컴퓨터 IP>:{port})', flush=True)
    ThreadingHTTPServer((host, port), H).serve_forever()
