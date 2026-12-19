"""One learned team policy, built from a checkpoint and used alike by training rollouts, branch rollouts, audits and
evaluations: the task actor (candidate attention over the task options) and, when the checkpoint has one, the
structural value head over compositions (compose.py), which decides first wherever a FORM is possible. Old
checkpoints (a bare actor state, or no 'struct') keep their behaviour: the actor sees FORM candidates itself."""
import json

import numpy as np

import compose
import features as F


class _NpMLP:
    """ppo.mlp's forward in numpy (Linear, ReLU, ..., Linear), float32: what runs where torch is not (the mission
    node, the robots' Pis)."""
    def __init__(self, w, prefix):
        idx = sorted({int(k[len(prefix):].split('.')[0]) for k in w if k.startswith(prefix)})
        self.layers = [(w[f'{prefix}{i}.weight'].astype(np.float32), w[f'{prefix}{i}.bias'].astype(np.float32)) for i in idx]

    def __call__(self, x):
        for i, (W, b) in enumerate(self.layers):
            x = x @ W.T + b
            if i < len(self.layers) - 1:
                x = np.maximum(x, 0.)
        return x


class _NpActor:
    """ppo.Actor.forward for one unit: g (OWN,), X (K, CF), m (K,) -> logits (K,)."""
    def __init__(self, w):
        self.enc, self.head = _NpMLP(w, 'enc.'), _NpMLP(w, 'head.')
        self.aw, self.ab = w['att.weight'].astype(np.float32), w['att.bias'].astype(np.float32)

    def __call__(self, g, X, m):
        h = np.maximum(self.enc(np.concatenate([X, np.broadcast_to(g, (X.shape[0], g.shape[0]))], -1).astype(np.float32)), 0.)
        a = np.where(m, (h @ self.aw.T + self.ab)[:, 0], -1e9);a = np.exp(a - a.max());a /= a.sum()
        ctx = (a[:, None] * h).sum(0, keepdims=True)
        return np.where(m, self.head(np.concatenate([h, np.broadcast_to(ctx, h.shape)], -1))[:, 0], -1e9)


class _NpHead:
    """compose.SHead.forward for one decision: s (SD,), c (M, cd) -> q (M,)."""
    def __init__(self, w, temp, cd):
        self.q, self.temp, self.cd = _NpMLP(w, 'q.'), temp, cd

    def __call__(self, s, c):
        return self.q(np.concatenate([np.broadcast_to(s, (c.shape[0], s.shape[0])), c], -1).astype(np.float32))[:, 0] - c[:, 1] * 120. / self.temp


def load_npz(path):
    """A checkpoint exported by export_np.py: dict(actor={...}, struct={...} or None, meta...), numpy arrays."""
    z = np.load(path, allow_pickle=False);meta = json.loads(str(z['meta']))
    ck = dict(meta, actor={k[6:]: z[k] for k in z.files if k.startswith('actor/')}, np=True)
    st = {k[7:]: z[k] for k in z.files if k.startswith('struct/')}
    ck['struct'] = st or None
    return ck


class TeamPolicy:
    def __init__(self, ckpt):
        """ckpt: dict(actor=..., struct=state or None, s_temp, s_eps) or a bare actor state dict."""
        state = ckpt['actor'] if 'actor' in ckpt else ckpt
        self.np = bool(ckpt.get('np'))                                # numpy backend (export_np.py), else torch
        F.compat(state['enc.0.weight'].shape[1])
        if F.C1 != 'off':
            F.C1 = ckpt.get('c1', 'on') if 'actor' in ckpt else 'on'       # (a 'zero' ablation checkpoint is read as it was trained)
        if self.np:
            self.actor = _NpActor(state)
        else:
            import torch
            from ppo import Actor
            torch.set_num_threads(1);self.actor = Actor(cf=F.CF);self.actor.load_state_dict(state);self.actor.eval()
        self.head = None;self.temp = 30.;self.eps = 0.;self.prior = 0.;self.switch_s = 1.   # greedy: reconfigure only if it saves more than this
        self.last = {}                                                # per unit: last greedy task decision (watchdog)
        if 'actor' in ckpt and ckpt.get('struct'):
            self.temp = ckpt.get('s_temp', 30.);self.eps = ckpt.get('s_eps', 0.);self.prior = ckpt.get('s_prior', 0.)
            self.switch_s = ckpt.get('s_switch', 1.)
            cd = ckpt['struct']['q.0.weight'].shape[1] - compose.SD           # (heads before MERGE read 18 option features)
            if self.np:
                self.head = _NpHead(ckpt['struct'], self.temp, cd)
            else:
                self.head = compose.SHead(temp=self.temp, cd=cd);self.head.load_state_dict(ckpt['struct']);self.head.eval()
        self.remote = bool(ckpt.get('merge', False)) if 'actor' in ckpt else False   # MERGE options (meet-to-merge)
        self.set_feat = bool(ckpt.get('set_feat', False)) if 'actor' in ckpt else False   # supply / demand of the whole set

    def load(self, ckpt):
        self.actor.load_state_dict(ckpt['actor'] if 'actor' in ckpt else ckpt)
        if self.head is not None:
            self.head.load_state_dict(ckpt['struct'])

    def task(self, env, uid, cs):
        """The task actor's view: (kept candidates, X, mask, own vector, logits). With a structural head the FORM
        candidates are not the actor's to choose."""
        if self.head is not None:
            cs = [c for c in cs if c['kind'] != 'FORM']
        kept, X, m = F.candidates(env, uid, cs);g = F.own(env, uid)
        if self.np:
            return kept, X, m, g, self.actor(g, X, m)
        import torch
        with torch.no_grad():
            lg = self.actor(torch.from_numpy(g)[None], torch.from_numpy(X)[None], torch.from_numpy(m)[None])[0].numpy()
        return kept, X, m, g, lg

    def struct(self, env, uid, opts):
        """q of each structural option (temperature units)."""
        S, C = compose.features(env, uid, opts, self.set_feat);C = C[:, :self.head.cd]
        if self.np:
            return self.head(S, C)
        import torch
        with torch.no_grad():
            return self.head(torch.from_numpy(S)[None], torch.from_numpy(C)[None])[0].numpy()

    def choose_task(self, env, uid, cs, mode, rng):
        kept, X, m, g, lg = self.task(env, uid, cs);p = np.exp(lg - lg.max());p /= p.sum()
        if mode != 'greedy':
            return kept[int(rng.choice(len(p), p=p))]
        # watchdog (deployment rule): no second WAIT in a row while nothing new was learned; and a unit that has made 10
        # decisions in a row without anything new happening to it (what it knows, its cargo) is in a deterministic cycle:
        # its next decision is drawn from the policy's own distribution (seeded by time: repeatable), which breaks the
        # cycle and keeps every option, coordination included
        u = env.units[uid];k = u.know
        key = (len(k.objs), sum(1 for r in k.objs.values() if r['cls'] is not None), k.goal is not None, len(u.cargo))
        wkey = (len(k.objs), k.goal is not None)                  # (the WAIT rule's key, as before)
        prev = self.last.get(uid);idle = prev[2] + 1 if prev and prev[1] == key else 0
        order = [int(i) for i in np.argsort(-lg) if i < len(kept)]          # (the logits are padded to the slot count)
        if prev and prev[3] == wkey and prev[0] == 'WAIT' and len(order) > 1:
            order = [i for i in order if kept[i]['kind'] != 'WAIT'] or order
        j = order[0]
        if idle >= 10:
            r = np.random.default_rng(int(env.t * 10) * 7919 + sum(map(ord, uid)));j = int(r.choice(len(p), p=p))
        self.last[uid] = (kept[j]['kind'], key, idle, wkey)
        return kept[j]

    def choose(self, env, uid, cs, mode='greedy', rng=None, eps=None):
        """The decision at this state: the structural head first (if any and a FORM is possible), else the actor."""
        opts = compose.options(cs, env, uid, self.remote) if self.head is not None else []
        if opts:
            q = self.struct(env, uid, opts)
            if compose.must_form(env, uid, opts):
                q = q.copy();q[0] = -np.inf
            j = compose.pick(q, mode, rng, self.temp, self.eps if eps is None else eps, self.switch_s, stay_prior=self.prior)
            if j:
                return opts[j]
        return self.choose_task(env, uid, cs, mode, rng)

    def play(self, env, rng, mode='sample', eps=None):
        """Play env to its end; the task return's time-dependent part (-t_end / H, -1 on timeout)."""
        k = 0;saved, self.last = self.last, dict(self.last)        # (a rollout continues this state's watchdog; never leaks back)
        while not env.done and k < 6000:
            for uid in env.decision_units():
                env.act(uid, self.choose(env, uid, env.candidates(uid), mode, rng, eps));k += 1
            env.advance()
        self.last = saved
        return -env.t / env.H - (0. if env.success else 1.)


def load(path):
    """A TeamPolicy from a .pt checkpoint (torch) or an exported .npz (numpy only)."""
    if str(path).endswith('.npz'):
        return TeamPolicy(load_npz(path))
    import torch
    return TeamPolicy(torch.load(path, map_location='cpu'))
