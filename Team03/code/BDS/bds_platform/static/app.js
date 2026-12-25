'use strict';
const $ = s => document.querySelector(s);
const STEPS = ['prepare', 'observe', 'measure', 'select', 'judge'];
const TIER = {balk: '보크', suspect: '보크 의심', normal: '정상', withheld: '판정 보류'};
const VIEW = {motion_sequence: '손 모음 이후 동작', pitcher_crop: '투수', feet_crop: '발', motion_graph: '움직임 그래프', consecutive_tile: '연속 16프레임'};
const sleep = ms => new Promise(r => setTimeout(r, ms));
let file = null, models = [], busy = false, lastResult = null;

/* ── 입력 ─────────────────────────────────────────────── */
function setFile(f) {
  file = f;
  $('#dropText').textContent = f.name;
  const v = $('#srcVideo'); v.src = URL.createObjectURL(f); v.classList.remove('hidden');
  v.onloadedmetadata = () => { $('#srcInfo').textContent = `${v.duration.toFixed(1)}초 · ${v.videoWidth}×${v.videoHeight}`; };
  $('#tStart').value = ''; $('#tEnd').value = '';
  updateRun();
}
$('#fileInput').onchange = e => e.target.files[0] && setFile(e.target.files[0]);
const drop = $('#drop');
['dragenter', 'dragover'].forEach(t => drop.addEventListener(t, e => { e.preventDefault(); drop.classList.add('over'); }));
['dragleave', 'drop'].forEach(t => drop.addEventListener(t, e => { e.preventDefault(); drop.classList.remove('over'); }));
drop.addEventListener('drop', e => e.dataTransfer.files[0] && setFile(e.dataTransfer.files[0]));

document.querySelectorAll('.source-tabs .tab').forEach(b => b.onclick = () => {
  document.querySelectorAll('.source-tabs .tab').forEach(x => x.classList.toggle('on', x === b));
  const cam = b.dataset.src === 'camera';
  drop.classList.toggle('hidden', cam); $('#cameraBox').classList.toggle('hidden', !cam);
});
let stream = null, rec = null, chunks = [];
$('#camStart').onclick = async () => {
  try {
    stream = await navigator.mediaDevices.getUserMedia({video: {width: 1280, height: 720}, audio: false});
    $('#cameraView').srcObject = stream; $('#recBtn').disabled = false;
  } catch (e) { showError('카메라를 열 수 없음: ' + e.message + '\n(다른 컴퓨터에서 접속한 경우 브라우저가 http 주소의 카메라를 막을 수 있음)'); }
};
$('#recBtn').onclick = () => {
  if (rec && rec.state === 'recording') { rec.stop(); return; }
  chunks = []; rec = new MediaRecorder(stream, {mimeType: MediaRecorder.isTypeSupported('video/webm;codecs=vp9') ? 'video/webm;codecs=vp9' : 'video/webm'});
  rec.ondataavailable = e => e.data.size && chunks.push(e.data);
  rec.onstop = () => {
    const name = 'camera_' + new Date().toTimeString().slice(0, 8).replace(/:/g, '') + '.webm';
    setFile(new File(chunks, name, {type: 'video/webm'})); $('#recBtn').textContent = '녹화 시작';
    document.querySelector('.seg[data-name="source"] button[data-v="self"]').click();   // 카메라 녹화는 직접 촬영
  };
  rec.start(); $('#recBtn').textContent = '녹화 정지';
};
document.querySelectorAll('[data-set]').forEach(b => b.onclick = () => {
  const v = $('#srcVideo'); if (v.src) $('#' + b.dataset.set).value = v.currentTime.toFixed(1);
});
document.querySelectorAll('.seg').forEach(seg => seg.querySelectorAll('button').forEach(b => b.onclick = () => {
  seg.querySelectorAll('button').forEach(x => x.classList.toggle('on', x === b));
}));
const segVal = name => document.querySelector(`.seg[data-name="${name}"] button.on`).dataset.v;

/* ── 모델 ─────────────────────────────────────────────── */
async function loadModels() {
  const r = await (await fetch('/api/models')).json();
  $('#modelState').textContent = r.state || '';
  if (!models.length) {
    models = r.models; const sel = $('#modelSelect'); sel.innerHTML = '';
    for (const m of models) {
      const o = document.createElement('option'); o.value = m.id; o.disabled = !m.ready;
      o.textContent = (m.name || m.id) + (m.ready ? '' : ' (준비 안 됨)'); sel.appendChild(o);
    }
    const def = models.find(m => m.id === r.default && m.ready) || models.find(m => m.ready);
    if (def) sel.value = def.id;
    sel.onchange = () => { showModelNote(); fetch('/api/preload?model=' + sel.value, {method: 'POST'}); };
    showModelNote(); updateRun();
  }
}
function showModelNote() {
  const m = models.find(x => x.id === $('#modelSelect').value);
  $('#modelNote').textContent = m ? (m.problem || m.note || '') : '';
}
setInterval(() => loadModels().catch(() => {}), 3000);
function updateRun() { $('#runBtn').disabled = busy || !file || !$('#modelSelect').value; }

/* ── 단계 표시 ─────────────────────────────────────────── */
function setStep(s) {
  const k = STEPS.indexOf(s);
  document.querySelectorAll('#steps li').forEach((li, i) => {
    li.classList.toggle('done', k < 0 ? true : i < k); li.classList.toggle('active', i === k);
  });
  const view = {prepare: 'vPrepare', observe: 'vObserve', measure: 'vMeasure', select: 'vMeasure', judge: 'vJudge'}[s];
  ['idle', 'vPrepare', 'vObserve', 'vMeasure', 'vJudge'].forEach(v => $('#' + v).classList.toggle('hidden', v !== view));
}
const api = id => fetch('/api/jobs/' + id).then(r => r.json());
const fileUrl = (id, p) => `/api/jobs/${id}/file/${p}`;
async function waitFor(id, pred, onTick) {
  for (;;) {
    const s = await api(id);
    if (onTick) onTick(s);
    if (s.state === 'error') throw new Error(s.error || '처리 실패');
    if (pred(s)) return s;
    await sleep(500);
  }
}
const past = (s, step) => s.state === 'done' || STEPS.indexOf(s.stage) > STEPS.indexOf(step) || s.stage === 'done';

/* ── 실행 ─────────────────────────────────────────────── */
$('#runBtn').onclick = run;
async function run() {
  busy = true; updateRun(); hideError(); $('#result').classList.add('hidden');
  const t0 = Date.now();
  $('#upBar').style.width = '0'; $('#obsBar').style.width = '0'; $('#obsText').textContent = ''; $('#thumbStrip').innerHTML = '';
  setStep('prepare');
  const pv = $('#prepVideo'); pv.src = URL.createObjectURL(file); pv.currentTime = Number($('#tStart').value || 0); pv.play().catch(() => {});
  try {
    const q = new URLSearchParams({name: file.name, model: $('#modelSelect').value, runners: segVal('runners'), posture: segVal('posture'), source: segVal('source'),
                                   start: $('#tStart').value, end: $('#tEnd').value});
    const id = await upload('/api/jobs?' + q, file);
    $('#prepText').textContent = '영상 확인 중';
    let s = await waitFor(id, x => past(x, 'prepare'));
    await sleep(Math.max(0, 1400 - (Date.now() - t0)));
    await play(id, s, true);
  } catch (e) { showError(e.message); setStep(null); $('#idle').classList.remove('hidden'); $('#vPrepare').classList.add('hidden'); }
  busy = false; updateRun(); refreshHistory();
}
function upload(url, f) {
  return new Promise((ok, bad) => {
    const x = new XMLHttpRequest(); x.open('POST', url);
    x.upload.onprogress = e => { if (e.lengthComputable) { const p = e.loaded / e.total * 100; $('#upBar').style.width = p + '%'; $('#prepText').textContent = `업로드 ${p.toFixed(0)}%`; } };
    x.onload = () => { try { const r = JSON.parse(x.responseText); r.id ? ok(r.id) : bad(new Error(r.error || '업로드 실패')); } catch (e) { bad(e); } };
    x.onerror = () => bad(new Error('업로드 실패')); x.send(f);
  });
}

async function play(id, s, animate) {
  // 관측
  if (animate && !past(s, 'observe')) {
    setStep('observe'); const img = $('#liveImg'); img.src = fileUrl(id, 'preview.jpg?' + Date.now());
    s = await waitFor(id, x => past(x, 'observe'), x => {
      const o = x.observe; if (!o) return;
      $('#obsBar').style.width = (o.done / o.total * 100) + '%';
      $('#obsText').textContent = `${o.done} / ${o.total} 프레임`;
      const im = new Image(); im.onload = () => { img.src = im.src; }; im.src = fileUrl(id, 'live.jpg?' + Date.now());
    });
  }
  if (animate) s = await waitFor(id, x => x.series || x.state === 'done');
  // 측정
  let series = null;
  if (s.series || s.images) {
    series = await (await fetch(fileUrl(id, 'series.json'))).json().catch(() => null);
  }
  if (series) {
    setStep('measure');
    await drawChart(series, animate ? 2600 : 0, s.result && s.result.markers);
    setStep('select');
    await showThumbs(id, series, s.images || [], animate);
  }
  // 판정
  setStep('judge');
  const g = document.querySelector('.gauge'); g.classList.add('wait'); $('#gaugeFill').style.width = '0';
  $('#gaugeText').textContent = '';
  if (!s.result) s = await waitFor(id, x => x.state === 'done');
  const r = s.result; lastResult = r;
  document.querySelector('.gauge-title').textContent = (r.b07_rule || r.b01_rule) ? '모델 보크 점수' : '보크 확률';
  if (r.thresholds) { $('#tickS').style.left = r.thresholds.suspect * 100 + '%'; $('#tickB').style.left = r.thresholds.balk * 100 + '%'; }
  g.classList.remove('wait');
  if (r.p_balk != null) {
    await sleep(50);
    $('#gaugeFill').style.background = `var(--${r.qwen_binary_tier || r.qwen_tier || r.tier})`; $('#gaugeFill').style.width = (r.p_balk * 100) + '%';
    if (animate) await countUp($('#gaugeText'), r.p_balk, 1400); else $('#gaugeText').textContent = r.p_balk.toFixed(2);
  } else { $('#gaugeText').textContent = '—'; }
  if (animate) await sleep(500);
  setStep(null);
  if (series) { $('#vMeasure').classList.remove('hidden'); }
  showResult(id, s, animate);
}
async function countUp(el, v, ms) {
  const t0 = performance.now();
  for (;;) { const k = Math.min(1, (performance.now() - t0) / ms); el.textContent = (v * (1 - Math.pow(1 - k, 3))).toFixed(2); if (k >= 1) return; await new Promise(requestAnimationFrame); }
}

/* ── 움직임 그래프 ─────────────────────────────────────── */
let chartX = null;
function drawChart(sr, ms, markers) {
  const c = $('#chart'), g = c.getContext('2d'), W = c.width, H = c.height, L = 70, R = 20;
  const pts = sr.points; if (!pts.length) return Promise.resolve();
  const f0 = pts[0].f, f1 = pts[pts.length - 1].f || 1;
  const X = f => L + (W - L - R) * (f - f0) / Math.max(1, f1 - f0); chartX = X;
  const top = [16, 120], bot = [160, 330];
  const sp = pts.flatMap(p => [p.torso, p.arms, p.legs]).filter(v => v != null).sort((a, b) => a - b);
  const smax = Math.max(sr.limit * 5, sp.length ? sp[Math.floor(sp.length * .97)] : 1);
  const Yg = v => top[1] - (top[1] - top[0]) * Math.min(v, .5) / .5;
  const Ys = v => bot[1] - (bot[1] - bot[0]) * Math.min(v, smax) / smax;
  const tlabel = f => { const p = pts.find(q => q.f >= f); return p && p.t != null ? p.t.toFixed(1) + 's' : 'f' + f; };
  function frame(k) {
    g.clearRect(0, 0, W, H); g.font = '15px sans-serif'; g.fillStyle = '#8a8f9c';
    g.fillText('손목 간격', 8, top[0] + 14); g.fillText('움직임', 8, bot[0] + 14);
    if (sr.hand_join_version) {
      g.font = '11px sans-serif'; g.fillStyle = '#50b8cf';
      g.fillText('하늘색: 글러브 보완', L + 8, top[0] - 5);
      g.fillStyle = '#d7a64d'; g.fillText('노란색: 짧은 가림 추정', L + 160, top[0] - 5);
    }
    g.fillStyle = '#e9e4da'; g.font = '13px sans-serif';
    g.fillText('몸통', 8, bot[0] + 38); g.fillStyle = '#d06a3a'; g.fillText('팔', 8, bot[0] + 58); g.fillStyle = '#9d8bd0'; g.fillText('다리', 8, bot[0] + 78);
    const fk = f0 + (f1 - f0) * k;
      for (const r of (sr.glove_join_runs || [])) if (r.a <= fk) {
        g.fillStyle = r.kind === 'observed' ? 'rgba(80,184,207,.75)' : 'rgba(215,166,77,.8)';
        g.fillRect(X(r.a), top[1] - 7, Math.max(2, X(Math.min(r.b, fk))-X(r.a)), 6);
      }
    // 구간 음영
    for (const r of sr.low) if (r.a != null && r.a <= fk) { g.fillStyle = 'rgba(61,123,224,.10)'; g.fillRect(X(r.a), bot[0], Math.max(2, X(Math.min(r.b, fk)) - X(r.a)), bot[1] - bot[0]); }
    for (const r of sr.stops) if (r.a != null && r.a <= fk) { g.fillStyle = 'rgba(242,194,48,.45)'; g.fillRect(X(r.a), top[0], Math.max(2, X(Math.min(r.b, fk)) - X(r.a)), bot[1] - top[0]); }
    for (const e of sr.episodes) if (e.join != null && e.join <= fk) { g.fillStyle = 'rgba(47,158,98,.10)'; g.fillRect(X(e.join), top[0], Math.max(2, X(Math.min(e.end ?? fk, fk)) - X(e.join)), top[1] - top[0]); }
    // 기준선
    g.setLineDash([5, 5]); g.strokeStyle = '#2f9e62'; g.lineWidth = 1; g.beginPath(); g.moveTo(L, Yg(sr.close_gap)); g.lineTo(W - R, Yg(sr.close_gap)); g.stroke();
    g.strokeStyle = '#3d7be0'; g.beginPath(); g.moveTo(L, Ys(sr.limit)); g.lineTo(W - R, Ys(sr.limit)); g.stroke(); g.setLineDash([]);
    g.strokeStyle = '#2c313b'; g.beginPath(); g.moveTo(L, top[1]); g.lineTo(W - R, top[1]); g.moveTo(L, bot[1]); g.lineTo(W - R, bot[1]); g.stroke();
    const line = (key, Y, col, w) => {
      g.strokeStyle = col; g.lineWidth = w; g.beginPath(); let on = false;
      for (const p of pts) { if (p.f > fk) break; const v = p[key]; if (v == null) { on = false; continue; } const x = X(p.f), y = Y(v); on ? g.lineTo(x, y) : g.moveTo(x, y); on = true; }
      g.stroke();
    };
    line('gap', Yg, '#4fc386', 2); line('torso', Ys, '#e9e4da', 1.6); line('arms', Ys, '#d06a3a', 1.3); line('legs', Ys, '#9d8bd0', 1.3);
    // 표시선
    g.font = '12px sans-serif';
    for (const e of sr.episodes) {
      if (e.join != null && e.join <= fk) mark(e.join, '#2f9e62', '손 모음');
      if (e.main != null && e.main <= fk) mark(e.main, '#d6453d', '투구 동작 시작');
    }
    // 시간 눈금
    g.fillStyle = '#7a8193'; g.font = '11px sans-serif';
    for (let i = 0; i <= 5; i++) { const f = f0 + (f1 - f0) * i / 5; g.fillText(tlabel(Math.round(f)), X(f) - 12, H - 22); }
    // 진행 커서
    if (k < 1) { g.strokeStyle = 'rgba(61,123,224,.8)'; g.lineWidth = 2; g.beginPath(); g.moveTo(X(fk), top[0]); g.lineTo(X(fk), bot[1]); g.stroke(); }
  }
  function mark(f, col, text) { g.strokeStyle = col; g.lineWidth = 2; g.beginPath(); g.moveTo(X(f), top[0]); g.lineTo(X(f), bot[1]); g.stroke(); g.fillStyle = col; g.fillText(text, X(f) + 4, bot[1] + 16); }
  if (!ms) { frame(1); return Promise.resolve(); }
  return new Promise(done => { const t0 = performance.now(); (function step() { const k = Math.min(1, (performance.now() - t0) / ms); frame(1 - Math.pow(1 - k, 2)); k < 1 ? requestAnimationFrame(step) : done(); })(); });
}
async function showThumbs(id, sr, images, animate) {
  const strip = $('#thumbStrip'); strip.innerHTML = '';
  const c = $('#chart'), g = c.getContext('2d'), scale = strip.clientWidth / c.width;
  const crops = images.filter(i => i.view === 'pitcher_crop' && i.frame != null);
  let extraLeft = 0;
  for (const im of images.filter(im => im.view !== 'motion_sequence')) {
    const el = document.createElement('img'); el.src = fileUrl(id, im.path); el.title = VIEW[im.view] || im.view;
    if (im.view === 'pitcher_crop' && im.frame != null && chartX) {
      el.style.left = Math.max(0, chartX(im.frame) * scale - 30) + 'px';
      g.setLineDash([3, 4]); g.strokeStyle = 'rgba(233,228,218,.45)'; g.lineWidth = 1; g.beginPath(); g.moveTo(chartX(im.frame), 16); g.lineTo(chartX(im.frame), 330); g.stroke(); g.setLineDash([]);
    } else { el.classList.add('extra'); el.style.right = extraLeft + 'px'; extraLeft += 90; }
    strip.appendChild(el);
    if (animate) { await sleep(140); requestAnimationFrame(() => el.classList.add('show')); } else el.classList.add('show');
  }
  if (animate) await sleep(900);
}


// MOTION_REUSE_V11_START
function attachReuseButton(id, s) {
  let button = document.getElementById('reuseObservationsBtn');
  if (!button) {
    button = document.createElement('button'); button.id = 'reuseObservationsBtn';
    button.type = 'button'; button.style.marginBottom = '16px';
    $('#result').prepend(button);
  }
  button.textContent = '관절 재사용 분석';
  button.title = '선택한 모델로 기존 영상과 관절 좌표를 재사용해 새 기록을 만듭니다';
  button.disabled = false;
  button.onclick = async () => {
    if (busy) return;
    busy = true; button.disabled = true; updateRun(); hideError();
    try {
      const model = $('#modelSelect').value;
      const response = await fetch('/api/jobs/' + encodeURIComponent(id) + '/reanalyze?' + new URLSearchParams({model}), {method:'POST'});
      const result = await response.json();
      if (!response.ok || !result.id) throw new Error(result.error || '재분석 요청 실패');
      $('#obsText').textContent = '저장된 관절 좌표 재사용 · 이미지와 측정값 재구성';
      $('#result').classList.add('hidden');
      const state = await waitFor(result.id, x => past(x, 'observe'));
      await play(result.id, state, true);
    } catch (e) { showError(e.message); }
    finally { busy = false; button.disabled = false; updateRun(); refreshHistory(); }
  };
}
// MOTION_REUSE_V11_END

/* ── 결과 ─────────────────────────────────────────────── */
function li(html) { const x = document.createElement('li'); x.innerHTML = html; return x; }
const esc = s => String(s).replace(/[&<>"]/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;'}[c]));
function showResult(id, s, speak) {
  const r = s.result; $('#result').classList.remove('hidden');
  attachReuseButton(id, s);
  const v = $('#verdict'); v.className = 'verdict ' + r.tier; v.textContent = TIER[r.tier] || r.tier;
  const th = r.thresholds;
  $('#pText').innerHTML = r.p_balk != null
    ? `보크 확률 <b>${r.p_balk.toFixed(2)}</b> · 보크 ≥ ${th.balk}, 의심 ≥ ${th.suspect}<br>${esc(r.model || '')}${r.model_kind === 'mock' ? ' (시험용)' : ''}`
    : esc(r.reason || '');
  // B01_B07_RESULT_V5_START
  if (r.b07_rule || r.b01_rule) {
    const rules = [r.rule_b01_applied ? 'B01' : null, r.rule_b07_applied ? 'B07' : null].filter(Boolean);
    const basis = rules.length ? rules.join('·') + ' 규칙으로 최종 보크 판정' + (r.b01_no_ball_policy_applied ? ' (공 미검출 정책)' : '') : r.gated_by_runner ? '주자 없음 조건 적용' : '모델 판정 적용';
    const score = r.p_balk != null ? r.p_balk.toFixed(2) : '—';
    $('#pText').innerHTML = `<b>${basis}</b><br>모델 보크 점수 ${score} · 모델 판정 ${esc(TIER[r.qwen_tier] || '확인 불가')}`;
    if (r.b01_decision_source === 'qwen') {
      const source = r.gated_by_runner ? '주자 없음 조건 적용' : r.rule_b07_applied ? 'B07 규칙 + Qwen 판단' : 'Qwen 판단 적용';
      const b01 = r.p_b01 != null ? r.p_b01.toFixed(2) : '미실행';
      const clauseOnly = r.b01_score_role === 'clause_only';
      const detail = clauseOnly ? 'B01 추가 점수는 전체 판정을 바꾸지 않음' : '이전 분석 (v9): B01 추가 점수를 최종 판정에 결합한 결과';
      const label = clauseOnly ? 'B01 조항 분류 점수' : 'B01 추가 점수';
      $('#pText').innerHTML = `<b>${source}</b><br>전체 보크 점수 ${score} · ${label} ${b01}<br>${detail}`;
    }
  }
  // B01_B07_RESULT_V5_END
  // MOTION_RESULT_V11_START
  if (r.motion_decision_source === 'qwen_joint') {
    const source = r.gated_by_runner ? '주자 없음 조건 적용' : r.rule_b07_applied ? 'B07 규칙 반영' : '시간순 동작 검토';
    const fmt = x => x == null ? '미실행' : x.toFixed(2);
    $('#pText').innerHTML = `<b>${source}</b><br>전체 점수 ${fmt(r.p_balk)} · B01 ${fmt(r.clause_scores.B01)} · B13 ${fmt(r.clause_scores.B13)}<br>조항별 추가 점수는 전체 판정을 바꾸지 않음`;
  }
  // MOTION_RESULT_V11_END
  const cl = $('#clauses'); cl.innerHTML = '';
  if (r.clauses && r.clauses.length) r.clauses.forEach(c => cl.appendChild(li(`<b>${esc(c.id)}</b> ${esc(c.name)}<br><span class="muted small">${esc(c.basis)}</span>`)));
  else cl.appendChild(li(r.tier === 'normal' ? '해당 없음' : '측정값으로 특정하지 못함'));
  const fa = $('#facts'); fa.innerHTML = ''; (r.facts || []).forEach(t => fa.appendChild(li(esc(t))));
  const de = $('#detections'); de.innerHTML = ''; (r.detections || []).forEach(t => de.appendChild(li(esc(t))));
  if (!(r.detections || []).length) de.appendChild(li('<span class="muted">없음</span>'));
  if (s.evidence_video) { $('#evBox').classList.remove('hidden'); $('#evVideo').src = fileUrl(id, s.evidence_video); }
  else { $('#evBox').classList.add('hidden'); $('#evVideo').removeAttribute('src'); }
  const no = $('#notes'); no.innerHTML = ''; (r.notes || []).forEach(t => no.appendChild(li(esc(t))));
  if (r.gated_by_runner) no.prepend(li('<b>주자 없음 가정으로 정상 처리</b>'));
  $('#consistency').textContent = r.consistency ? '측정값과 판정: ' + r.consistency : '';
  const gal = $('#gallery'); gal.innerHTML = '';
  for (const im of (s.images || [])) {
    const f = document.createElement('figure'); if (im.view === 'motion_graph' || im.view === 'consecutive_tile') f.className = 'wide';
    const cap = (VIEW[im.view] || im.view) + (im.window_id != null ? ` · 구간 ${im.window_id + 1}` : '') + (im.t != null ? ` · ${im.t.toFixed(2)}s` : '') + (im.frame != null ? ` · f${im.frame}` : '');
    f.innerHTML = `<img loading="lazy" src="${fileUrl(id, im.path)}"><figcaption>${esc(cap)}</figcaption>`;
    f.onclick = () => { $('#lbImg').src = fileUrl(id, im.path); $('#lbCap').textContent = cap; $('#lightbox').classList.remove('hidden'); };
    gal.appendChild(f);
  }
  const voice = {balk: '/api/voice/balk', suspect: '/api/voice/suspect'}[r.tier];
  $('#playVoice').classList.toggle('hidden', !voice);
  $('#playVoice').onclick = () => voice && new Audio(voice).play();
  if (speak && voice && $('#voiceOn').checked) new Audio(voice).play().catch(() => {});
  $('#result').scrollIntoView({behavior: 'smooth', block: 'start'});
}
$('#lightbox').onclick = () => $('#lightbox').classList.add('hidden');

/* ── 기록 ─────────────────────────────────────────────── */
async function refreshHistory() {
  const r = await (await fetch('/api/jobs')).json(); const ul = $('#history'); ul.innerHTML = '';
  for (const j of r.jobs) {
    const x = document.createElement('li');
    const tag = j.state === 'done' ? `<span class="tag ${j.tier}">${TIER[j.tier] || ''}</span>` : `<span class="muted">${j.state === 'error' ? '오류' : '처리 중'}</span>`;
    x.innerHTML = `<span class="name">${esc(j.filename || j.id)}</span>${tag}`;
    x.onclick = () => openJob(j.id); ul.appendChild(x);
  }
}
async function openJob(id) {
  if (busy) return;
  hideError(); const s = await api(id);
  if (s.state === 'error') { showError(s.error); return; }
  if (s.state !== 'done') return;
  busy = true; updateRun();
  try { await play(id, s, false); } catch (e) { showError(e.message); }
  busy = false; updateRun();
}
function showError(m) { const b = $('#errorBox'); b.textContent = m; b.classList.remove('hidden'); }
function hideError() { $('#errorBox').classList.add('hidden'); }

/* ── 첫 화면 ─────────────────────────────────────────── */
function enterApp(mode) {
  $('#hero').classList.add('leave'); $('#app').classList.remove('hidden');
  setTimeout(() => $('#hero').classList.add('hidden'), 700);
  const tab = document.querySelector(`.source-tabs .tab[data-src="${mode}"]`); if (tab) tab.click();
  if (mode === 'camera') $('#camStart').click();
}
$('#heroUp').onclick = () => { const inp = $('#fileInput'); inp.onchange = e => { if (e.target.files[0]) { setFile(e.target.files[0]); enterApp('file'); } }; inp.click(); };
$('#heroCam').onclick = () => { enterApp('camera'); document.querySelector('.seg[data-name="source"] button[data-v="self"]').click(); };
$('#toHero').onclick = () => { if (busy) return; $('#hero').classList.remove('hidden'); requestAnimationFrame(() => $('#hero').classList.remove('leave')); };

(function stars() {
  const c = $('#stars'), g = c.getContext('2d'); let S = [];
  function size() { c.width = innerWidth * devicePixelRatio; c.height = innerHeight * devicePixelRatio;
    S = Array.from({length: 160}, () => ({x: Math.random() * c.width, y: Math.random() * c.height, r: Math.random() * 1.4 + .3, p: Math.random() * 6.28, s: .4 + Math.random()})); }
  size(); addEventListener('resize', size);
  (function f(t) { if (!$('#hero').classList.contains('hidden')) { g.clearRect(0, 0, c.width, c.height);
    for (const a of S) { g.globalAlpha = .35 + .65 * Math.abs(Math.sin(a.p + t / 1000 * a.s)); g.fillStyle = '#fff'; g.beginPath(); g.arc(a.x, a.y, a.r * devicePixelRatio, 0, 6.28); g.fill(); } }
    requestAnimationFrame(f); })(0);
})();

(function baseball() {
  // 실밥 곡선: r(t) = ((1-b)cos t + b cos 3t, (1-b) sin t - b sin 3t, 2√(b(1-b)) sin 2t)  — 단위 구 위의 곡선
  const c = $('#ball'), g = c.getContext('2d'), b = .2, k = 2 * Math.sqrt(b * (1 - b)), N = 720;
  const seam = Array.from({length: N}, (_, i) => { const t = i / N * 2 * Math.PI;
    return [(1 - b) * Math.cos(t) + b * Math.cos(3 * t), (1 - b) * Math.sin(t) - b * Math.sin(3 * t), k * Math.sin(2 * t)]; });
  let mx = 0, my = 0; addEventListener('mousemove', e => { mx = e.clientX / innerWidth - .5; my = e.clientY / innerHeight - .5; });
  function size() { c.width = innerWidth * devicePixelRatio; c.height = innerHeight * devicePixelRatio; }
  size(); addEventListener('resize', size);
  const rot = (p, ax, ay, az) => { let [x, y, z] = p;
    let c1 = Math.cos(ax), s1 = Math.sin(ax); [y, z] = [y * c1 - z * s1, y * s1 + z * c1];
    let c2 = Math.cos(ay), s2 = Math.sin(ay); [x, z] = [x * c2 + z * s2, -x * s2 + z * c2];
    let c3 = Math.cos(az), s3 = Math.sin(az); [x, y] = [x * c3 - y * s3, x * s3 + y * c3]; return [x, y, z]; };
  (function f(t) {
    if (!$('#hero').classList.contains('hidden')) {
      const W = c.width, H = c.height, R = Math.min(W * .22, H * .36), cx = W * .72 + mx * 30 * devicePixelRatio, cy = H * .5 + Math.sin(t / 1600) * 12 * devicePixelRatio + my * 20 * devicePixelRatio;
      g.clearRect(0, 0, W, H);
      // 그림자 · 빛 번짐
      const glow = g.createRadialGradient(cx, cy, R * .9, cx, cy, R * 1.6); glow.addColorStop(0, 'rgba(170,190,255,.18)'); glow.addColorStop(1, 'rgba(170,190,255,0)');
      g.fillStyle = glow; g.beginPath(); g.arc(cx, cy, R * 1.6, 0, 6.28); g.fill();
      const body = g.createRadialGradient(cx - R * .38, cy - R * .42, R * .05, cx, cy, R);
      body.addColorStop(0, '#ffffff'); body.addColorStop(.45, '#ece8e0'); body.addColorStop(.85, '#a9adb8'); body.addColorStop(1, '#5d6270');
      g.fillStyle = body; g.beginPath(); g.arc(cx, cy, R, 0, 6.28); g.fill();
      // 가장자리 빛
      g.strokeStyle = 'rgba(190,205,255,.35)'; g.lineWidth = R * .008; g.beginPath(); g.arc(cx, cy, R * .99, -2.2, .2); g.stroke();
      const ax = .5 + my * .4, ay = t / 4200 + mx * .6, az = .35;
      const P = seam.map(p => rot(p, ax, ay, az));
      // 실밥 선 (앞면만, 가장자리로 갈수록 흐리게)
      for (const off of [-1, 1]) {
        g.beginPath(); let on = false;
        for (let i = 0; i <= N; i++) { const p = P[i % N], q = P[(i + 1) % N];
          const nx = p[0], ny = p[1]; const tx = q[0] - p[0], ty = q[1] - p[1]; const L = Math.hypot(tx, ty) || 1;
          const ox = -ty / L * .035 * off, oy = tx / L * .035 * off;
          if (p[2] < .05) { on = false; continue; }
          const x = cx + (nx + ox * p[2]) * R, y = cy + (ny + oy * p[2]) * R; on ? g.lineTo(x, y) : g.moveTo(x, y); on = true; }
        g.strokeStyle = 'rgba(160,40,40,.35)'; g.lineWidth = R * .006; g.stroke();
      }
      // 빨간 실 땀
      for (let i = 0; i < N; i += 9) { const p = P[i], q = P[(i + 3) % N]; if (p[2] < .08) continue;
        const tx = q[0] - p[0], ty = q[1] - p[1], L = Math.hypot(tx, ty) || 1, ux = tx / L, uy = ty / L, a = .055 * p[2];
        const x = cx + p[0] * R, y = cy + p[1] * R;
        g.strokeStyle = `rgba(214,52,46,${.35 + .65 * p[2]})`; g.lineWidth = R * .014 * (.5 + p[2] * .5); g.lineCap = 'round';
        g.beginPath(); g.moveTo(x - uy * a * R - ux * a * .6 * R, y + ux * a * R - uy * a * .6 * R); g.lineTo(x, y); g.lineTo(x + uy * a * R - ux * a * .6 * R, y - ux * a * R - uy * a * .6 * R); g.stroke(); }
      // 하이라이트
      const hl = g.createRadialGradient(cx - R * .45, cy - R * .5, 0, cx - R * .45, cy - R * .5, R * .5);
      hl.addColorStop(0, 'rgba(255,255,255,.55)'); hl.addColorStop(1, 'rgba(255,255,255,0)'); g.fillStyle = hl; g.beginPath(); g.arc(cx, cy, R, 0, 6.28); g.fill();
    }
    requestAnimationFrame(f);
  })(0);
})();

loadModels(); refreshHistory();
