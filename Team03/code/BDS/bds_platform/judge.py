"""판정기: models/<이름>/model.json 을 읽어 보크 확률(p_balk)을 계산한다.

kind=qwen : Qwen3-VL-8B + LoRA 어댑터. 학습 때와 같은 입력(사진 13장 + 측정값 글)을 만들고,
            정답 JSON의 balk 값 바로 앞까지 넣었을 때 true/false 다음 토큰 확률로 p_balk 계산 (생성 없음).
kind=mock : 모델 없이 화면·흐름을 점검하는 시험용. 측정값 규칙으로 임의의 확률을 만든다. 실제 판정 아님.
"""
import gc, hashlib, json, sys, threading, time
from pathlib import Path
from qwen_objects import GUIDANCE, VERSION
from glove_join import GUIDANCE as HAND_GUIDANCE, VERSION as HAND_VERSION
from ball_evidence import GUIDANCE as BALL_GUIDANCE, VERSION as BALL_VERSION
from input_views import subset_collator, records
import qwen_b01
import qwen_motion

OLD_INSTRUCTION = '답은 JSON {"balk": true} 또는 {"balk": false}만 출력하세요. '
INSTRUCTIONS = {
    'binary': OLD_INSTRUCTION,
    'full': ('답은 JSON 하나만 출력하세요. 형식: {"balk": true 또는 false, "clauses": [해당 조항 번호, 없으면 빈 목록], '
             '"reason": "판단: … 관측: …"}. balk를 맨 앞에 쓰세요. '),
    'clauses': ('답은 JSON 하나만 출력하세요. 형식: {"balk": true 또는 false, "clauses": [해당 조항 번호, 없으면 빈 목록]}. '
                'balk를 맨 앞에 쓰세요. '),
}
ANSWER = {'binary': '{"balk":true}', 'full': '{"balk": true}', 'clauses': '{"balk": true}'}
RULE_TEXT_PATCH = {'old': None, 'old_0.2': ('0.1초는 실험용 저동작 검출 기준', '0.2초는 실험용 저동작 검출 기준')}


def list_models(root):
    out = []
    for p in sorted(Path(root).glob('*/model.json')):
        try:
            m = json.loads(p.read_text(encoding='utf-8')); m['id'] = p.parent.name; m['dir'] = str(p.parent)
            if m.get('kind') == 'qwen':
                ad = p.parent / m.get('adapter', 'adapter')
                m['ready'] = (ad / 'adapter_config.json').is_file()
                if not m['ready']: m['problem'] = f'어댑터 폴더가 없음: {ad}'
            else:
                m['ready'] = True
            out.append(m)
        except Exception as e:  # 잘못된 설명 파일은 목록에서 표시만
            out.append(dict(id=p.parent.name, name=p.parent.name, ready=False, problem=str(e)))
    return out


class MockJudge:
    def __init__(self, manifest, code, settings): self.m = manifest

    def p_balk(self, packet, cache_dir):
        eps = (packet['measurements'].get('phase_context') or {}).get('episodes') or []
        e = next((x for x in eps if x.get('main_action_candidate_frame') is not None), None)
        time.sleep(1.5)
        if e is None: return 0.30
        return 0.20 if e.get('post_join_pre_action_low_motion') else 0.90


class QwenJudge:
    def __init__(self, manifest, code, settings):
        self.m = manifest; code = str(code)
        if code not in sys.path: sys.path.insert(0, code)
        import qwen_train as Q
        self.Q = Q; self._orig = Q.prompt_text   # 원래 프롬프트 함수 (파일은 수정하지 않음)
        self.instruction = manifest.get('instruction', 'binary')
        self.rule_patch = RULE_TEXT_PATCH[manifest.get('rule_text', 'old')]
        self.settings = settings
        self.views = manifest.get('views')
        self.prompt_replace = manifest.get('prompt_replace', [])
        adapter = Path(manifest['dir']) / manifest.get('adapter', 'adapter')
        self.model, self.processor = Q.load_adapter(adapter, settings['max_pixels'], True)
        self.model.eval()
        tok = self.processor.tokenizer
        one = lambda ws: {tok.encode(w, add_special_tokens=False)[0] for w in ws if len(tok.encode(w, add_special_tokens=False)) == 1}
        self.true_ids, self.false_ids = one([' true', 'true']), one([' false', 'false'])
        if not self.true_ids or not self.false_ids: raise RuntimeError('true/false 토큰 확인 실패')

    def _prompt(self, packet, query='balk'):
        Q = self.Q
        import measurements
        base = measurements.RULE_TEXT
        previous_rule = Q.RULE_TEXT
        try:
            Q.RULE_TEXT = base.replace(*self.rule_patch) if self.rule_patch else base
            text = self._orig(qwen_b01.base_packet(packet))
        finally:
            Q.RULE_TEXT = previous_rule
        if self.instruction != 'binary':
            if text.count(OLD_INSTRUCTION) != 1: raise ValueError('프롬프트 출력 지시 문장을 찾지 못함')
            text = text.replace(OLD_INSTRUCTION, INSTRUCTIONS[self.instruction])
        for old, new in getattr(self, 'prompt_replace', []):
            if text.count(old) != 1: raise ValueError('입력 설명 문장을 찾지 못함: ' + old[:50])
            text = text.replace(old, new)
        if 'object_observations' in packet['measurements']:
            text = GUIDANCE + '\n' + text
        if 'hand_join_evidence' in packet['measurements']:
            text = HAND_GUIDANCE + '\n' + text
        if 'ball_sequence' in packet['measurements']:
            text = BALL_GUIDANCE + '\n' + text
        if getattr(self,'m',{}).get('motion_sequence'):
            text += qwen_motion.prompt_suffix(query)
        elif getattr(self,'m',{}).get('b01_decision') == 'qwen' and query == 'b01':
            text += qwen_b01.prompt_suffix(packet,b01_only=True)
        return text

    def p_balk(self, packet, cache_dir):
        return self._score(packet,cache_dir,'balk')

    def p_b01(self, packet, cache_dir):
        if self.m.get('b01_decision')!='qwen' and not self.m.get('motion_sequence'):raise ValueError('Qwen B01 mode is disabled')
        return self._score(packet,cache_dir,'b01')

    def p_b13(self, packet, cache_dir):
        if not self.m.get('motion_sequence'):raise ValueError('Qwen sequence mode is disabled')
        return self._score(packet,cache_dir,'b13')

    def _score(self, packet, cache_dir, query):
        import torch
        Q = self.Q
        prompt = self._prompt(packet,query)
        audit_dir = Path(cache_dir).parent
        prefix='qwen_'+query if query in ('b01','b13') else 'qwen'
        (audit_dir / (prefix+'_prompt.txt')).write_text(prompt, encoding='utf-8')
        old_prompt, old_target = Q.prompt_text, Q.target_text
        Q.prompt_text = lambda p: self._prompt(p,query)
        Q.target_text = lambda row: ANSWER[self.instruction]
        try:
            cls = subset_collator(Q, self.views) if self.views else Q.ClipCollator
            collator = cls(self.processor, [packet], cache_dir, self.settings['max_tokens'], 36 if self.m.get('motion_sequence') else 13)
            enc = collator.encode(dict(id=packet['id']), True)
        finally:
            Q.prompt_text, Q.target_text = old_prompt, old_target
        audit = dict(collator.last_input_audit)
        audit.update(model_id=self.m.get('id'), input_views=self.views,query=query,
                     motion_sequence_version=qwen_motion.VERSION if self.m.get('motion_sequence') else None,
                     b01_prompt_version=qwen_b01.VERSION if self.m.get('b01_decision')=='qwen' else None,
                     input_image_records=records(packet,self.views),
                     consecutive_tile_used=any(r['view']=='consecutive_tile' for r in records(packet,self.views)))
        objects = packet['measurements'].get('object_observations')
        audit.update(object_context_used=objects is not None,
                     hand_join_version=HAND_VERSION if 'hand_join_evidence' in packet['measurements'] else None,
                     ball_sequence_version=BALL_VERSION if 'ball_sequence' in packet['measurements'] else None,
                     object_input_version=VERSION if objects is not None else None,
                     prompt_sha256=hashlib.sha256(prompt.encode('utf-8')).hexdigest(),
                     object_context_sha256=hashlib.sha256(json.dumps(objects, ensure_ascii=False, sort_keys=True, allow_nan=False).encode('utf-8')).hexdigest() if objects is not None else None,
                     object_input_adapter_retrained=False, max_tokens=self.settings['max_tokens'])
        (audit_dir / (prefix+'_input_audit.json')).write_text(json.dumps(audit, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        labels = enc.pop('labels')[0].tolist()
        n = next(i for i, v in enumerate(labels) if v != -100)
        both = self.true_ids | self.false_ids
        k = next(i for i, v in enumerate(labels[n:]) if v in both)
        cut = n + k
        batch = {key: (v[:, :cut] if key in ('input_ids', 'attention_mask') else v) for key, v in enc.items()}
        batch = {key: v.to('cuda:0') for key, v in batch.items()}
        Q.clear_rope(self.model)
        with torch.inference_mode():
            lg = self.model(**batch, use_cache=False, logits_to_keep=1).logits[0, -1].float()
        t = torch.logsumexp(lg[list(self.true_ids)], 0); f = torch.logsumexp(lg[list(self.false_ids)], 0)
        return float(torch.sigmoid(t - f))

    def close(self):
        import torch
        del self.model; gc.collect(); torch.cuda.empty_cache()


class JudgeHolder:
    """한 번에 모델 하나만 GPU에 올림. 다른 모델을 고르면 내리고 새로 올림."""
    def __init__(self, code, settings):
        self.code, self.settings = code, settings
        self.current = None; self.current_id = None; self.state = '대기'; self.lock = threading.Lock()

    def get(self, manifest):
        with self.lock:
            if self.current_id == manifest['id']: return self.current
            if self.current is not None and hasattr(self.current, 'close'): self.current.close()
            self.current = None; self.current_id = None
            self.state = f"{manifest.get('name', manifest['id'])} 불러오는 중"
            cls = QwenJudge if manifest.get('kind') == 'qwen' else MockJudge
            try:
                self.current = cls(manifest, self.code, self.settings); self.current_id = manifest['id']
                self.state = f"{manifest.get('name', manifest['id'])} 준비됨"
            except Exception as e:
                self.state = f'모델 불러오기 실패: {e}'
                raise
            return self.current
