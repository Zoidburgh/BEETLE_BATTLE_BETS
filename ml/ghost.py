"""GHOST: a copy of how somebody plays (a person, our bot, another brain), learned from recorded fights. Only copying, no winning or losing (plans/train_your_beetle_plan.md, THREE WAYS TO TEACH).
A recorded fight = X (what the brain would have seen, one row per decision, ml.brain.see) and A (what was pressed then: per head 0, 1 or 2, the longest pressed of the STEPS physics steps).
Needs PyTorch (../ml_env)."""
import json, time
import numpy as np
from ml.brain import HEADS, KEYS, SEE_VERSION, SEES, load

LAST = slice(-2 * HEADS, None)       # the inputs that say what it pressed just before


def pressed(keys):
    """The keys of the physics steps of one decision -> what each head did for most of them."""
    k = np.asarray(keys, int)
    out = np.zeros(HEADS, int)
    for h in range(HEADS):
        a, b = (k & KEYS[h, 1]) > 0, (k & KEYS[h, 2]) > 0
        n = [0, (a & ~b).sum(), (b & ~a).sum()]
        n[0] = len(k) - n[1] - n[2]
        out[h] = int(np.argmax(n))
    return out


def copy(X, A, fights, start=None, blind=True, held=0.15, lr=1e-3, decay=1e-4, patience=15, most=300, luck=0):
    """Learns to press A when it sees X. fights: which fight each row is from: whole fights are held back, and it stops when it gets no better on those.
    start: brain file to bend (None = from nothing). blind: does not see its own last keys: otherwise the easiest way to be right is to repeat them, and it plays nothing like the one it copies.
    Returns the weights and how well it does on the fights held back (mean log chance of the keys really pressed)."""
    import torch
    from torch import nn
    torch.manual_seed(luck)
    size = SEES[SEE_VERSION]
    net = nn.Sequential(nn.Linear(size, 128), nn.Tanh(), nn.Linear(128, 128), nn.Tanh(), nn.Linear(128, 3 * HEADS))
    with torch.no_grad():
        if start:
            q = load(start)
            for i, l in enumerate((0, 2, 4)):
                net[l].weight.copy_(torch.tensor(q[2 * i].T)); net[l].bias.copy_(torch.tensor(q[2 * i + 1]))
        else:
            net[-1].weight *= 0.01
    X = np.array(X, np.float32)
    if blind:
        X[:, LAST] = 0.0
    who = np.unique(fights)
    back = np.random.default_rng(luck).permutation(who)[:max(1, round(held * len(who)))]
    test = np.isin(fights, back)
    x, a, xt, at = (torch.tensor(q) for q in (X[~test], np.asarray(A)[~test], X[test], np.asarray(A)[test]))
    opt = torch.optim.AdamW(net.parameters(), lr, weight_decay=decay)
    loss = lambda x, a: nn.functional.cross_entropy(net(x).view(-1, 3), a.reshape(-1).long())

    def weights():
        w = [q for l in (0, 2, 4) for q in (net[l].weight.detach().numpy().T.copy(), net[l].bias.detach().numpy().copy())]
        if blind:
            w[0][LAST] = 0.0
        return w
    best, kept, since = 1e9, None, 0
    for _ in range(most):
        for i in torch.randperm(len(x)).split(256):
            opt.zero_grad(); loss(x[i], a[i]).backward(); opt.step()
        with torch.no_grad():
            now = float(loss(xt, at))
        if now < best - 1e-4:
            best, kept, since = now, weights(), 0
        else:
            since += 1
            if since >= patience:
                break
    return kept, -best


def save(path, weights, kinds, **info):
    np.savez(path, see=SEE_VERSION, kinds=list(kinds), info=json.dumps(dict(ghost=True, date=time.strftime('%Y-%m-%d %H:%M'), **info)), **{f'p{i}': q for i, q in enumerate(weights)})
