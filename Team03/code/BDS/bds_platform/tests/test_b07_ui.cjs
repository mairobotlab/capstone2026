// Exercise the actual result renderer with a small DOM stand-in. No GPU needed.
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert');
const src = fs.readFileSync(path.join(__dirname, '..', 'static', 'app.js'), 'utf8');
const start = src.indexOf('function li(html)'), end = src.indexOf("$('#lightbox').onclick", start);
assert(start >= 0 && end > start);
const program = src.slice(start, end);
function element() { return {innerHTML:'',textContent:'',className:'',children:[],classList:{add(){},remove(){},toggle(){}},
  appendChild(n){this.children.push(n);},prepend(n){this.children.unshift(n);},removeAttribute(){},scrollIntoView(){}}; }
function render(result) {
  const nodes = new Map();
  const ctx = {TIER:{balk:'보크',normal:'정상',suspect:'의심'},VIEW:{},
    $:s=>{ if(!nodes.has(s))nodes.set(s,element());return nodes.get(s); },
    attachReuseButton:()=>{},document:{createElement:element},fileUrl:()=>'', input:{result,images:[]}};
  vm.createContext(ctx);vm.runInContext(program,ctx);vm.runInContext("showResult('test',input,false)",ctx);
  return nodes;
}
const base={p_balk:.08,thresholds:{balk:.85,suspect:.5},model:'test',clauses:[],facts:[],notes:[],detections:[],markers:[]};
let n=render({...base,tier:'balk',qwen_tier:'normal',rule_b07_applied:true,b07_rule:{state:'MATCH'},
  clauses:[{id:'6.02(a)(7)',name:'투수판 미접촉',basis:'f18~f20'}]});
assert.equal(n.get('#verdict').textContent,'보크');
assert(n.get('#pText').innerHTML.includes('B07 규칙으로 최종 보크 판정'));
assert(n.get('#pText').innerHTML.includes('0.08'));assert(n.get('#pText').innerHTML.includes('모델 판정 정상'));
assert(n.get('#clauses').children[0].innerHTML.includes('6.02(a)(7)'));
n=render({...base,tier:'normal',qwen_tier:'normal',b07_rule:{state:'UNKNOWN'}});
assert.equal(n.get('#verdict').textContent,'정상');assert(n.get('#pText').innerHTML.includes('모델 판정 적용'));
n=render({...base,p_balk:.95,tier:'normal',qwen_tier:'balk',gated_by_runner:true,b07_rule:{state:'MATCH'}});
assert(n.get('#pText').innerHTML.includes('주자 없음 조건 적용'));
n=render({...base,tier:'normal'});assert(n.get('#pText').innerHTML.includes('보크 확률'));
n=render({...base,tier:'balk',qwen_tier:'normal',rule_b01_applied:true,b01_rule:{state:'MATCH'}});
assert.equal(n.get('#verdict').textContent,'보크');assert(n.get('#pText').innerHTML.includes('B01 규칙으로 최종 보크 판정'));
n=render({...base,tier:'balk',qwen_tier:'normal',rule_b01_applied:true,rule_b07_applied:true,b01_rule:{state:'MATCH'},b07_rule:{state:'MATCH'}});
assert(n.get('#pText').innerHTML.includes('B01·B07 규칙으로 최종 보크 판정'));
n=render({...base,tier:'balk',qwen_tier:'normal',rule_b01_applied:true,b01_no_ball_policy_applied:true,b01_rule:{state:'MATCH'}});
assert(n.get('#pText').innerHTML.includes('공 미검출 정책'));
n=render({...base,tier:'balk',qwen_tier:'balk',qwen_binary_tier:'normal',b01_decision_source:'qwen',b01_score_role:'clause_only',p_b01:.95,b01_rule:{state:'MATCH'}});
assert(n.get('#pText').innerHTML.includes('Qwen 판단 적용'));
assert(n.get('#pText').innerHTML.includes('B01 조항 분류 점수 0.95'));
assert(!n.get('#pText').innerHTML.includes('공 미검출 정책'));
n=render({...base,tier:'normal',qwen_tier:'normal',qwen_binary_tier:'normal',b01_decision_source:'qwen',b01_score_role:'clause_only',p_b01:null,b01_rule:{state:'UNKNOWN'}});
assert.equal(n.get('#verdict').textContent,'정상');
assert(n.get('#pText').innerHTML.includes('B01 조항 분류 점수 미실행'));
assert(n.get('#pText').innerHTML.includes('추가 점수는 전체 판정을 바꾸지 않음'));
n=render({...base,tier:'balk',qwen_tier:'balk',qwen_binary_tier:'normal',b01_decision_source:'qwen',p_b01:.95,b01_rule:{state:'MATCH'}});
assert(n.get('#pText').innerHTML.includes('이전 분석 (v9)'));
assert(!n.get('#pText').innerHTML.includes('추가 점수는 전체 판정을 바꾸지 않음'));
n=render({...base,tier:'normal',qwen_tier:'normal',motion_decision_source:'qwen_joint',clause_scores:{B01:null,B13:null}});
assert(n.get('#pText').innerHTML.includes('B01 미실행 · B13 미실행'));
n=render({...base,tier:'balk',qwen_tier:'balk',motion_decision_source:'qwen_joint',clause_scores:{B01:.96,B13:.08}});
assert(n.get('#pText').innerHTML.includes('B01 0.96 · B13 0.08'));
console.log('Result renderer: 12 cases passed.');
