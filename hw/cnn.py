"""
hw/cnn.py — a real convolutional neural network in pure numpy: inference (runs on any drone CPU, no GPU/framework) AND training.

Architecture (TinyCNN): conv3x3(F1) -> ReLU -> maxpool2 -> conv3x3(F2) -> ReLU -> global-average-pool -> dense(C) -> softmax.
Weights are plain arrays (np.savez, allow_pickle=False): a signed .swai package carries DATA only, never code (custom_ai.CnnRunner executes it).
Use: classify thermal / RGB patches cut out by the detector (person vs rock vs vehicle ...), or as a verification stage after YOLOv8.
Honest scope: this is a small model for 16x16..32x32 patches (the demo model is trained on synthetic thermal patches); for full-frame detection
use YOLOv8 (hw/vision.py). Train your own on customer data with tools/train_demo_cnn.py as a template.
"""
import io

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view as _swv


def _conv(x, W, b):
    """x (N,C,H,W) 'same' 3x3 conv -> (N,F,H,W); returns also the window view for backprop."""
    xp = np.pad(x, ((0, 0), (0, 0), (1, 1), (1, 1)))
    win = _swv(xp, (3, 3), axis=(2, 3))                      # (N,C,H,W,3,3)
    return np.einsum('nchwij,fcij->nfhw', win, W, optimize=True) + b[None, :, None, None], win


class TinyCNN:
    def __init__(self, f1=6, f2=12, classes=2, seed=0, params=None):
        if params is not None:
            self.p = params
            return
        r = np.random.default_rng(seed)
        self.p = {'W1': r.normal(0, np.sqrt(2 / 9), (f1, 1, 3, 3)), 'b1': np.zeros(f1),
                  'W2': r.normal(0, np.sqrt(2 / (9 * f1)), (f2, f1, 3, 3)), 'b2': np.zeros(f2),
                  'Wd': r.normal(0, np.sqrt(2 / f2), (f2, classes)), 'bd': np.zeros(classes)}

    # ---- inference
    def forward(self, x, cache=False):
        x = np.asarray(x, dtype=np.float64)
        if x.ndim == 2:
            x = x[None]
        x = x[:, None]                                            # (N,1,H,W)
        p = self.p
        z1, win1 = _conv(x, p['W1'], p['b1'])
        a1 = np.maximum(z1, 0)
        n, f, h, w = a1.shape
        h2, w2 = h // 2, w // 2
        r = a1[:, :, :h2 * 2, :w2 * 2].reshape(n, f, h2, 2, w2, 2)
        pooled = r.max(axis=(3, 5))
        z2, win2 = _conv(pooled, p['W2'], p['b2'])
        a2 = np.maximum(z2, 0)
        g = a2.mean(axis=(2, 3))
        logits = g @ p['Wd'] + p['bd']
        e = np.exp(logits - logits.max(axis=1, keepdims=True))
        probs = e / e.sum(axis=1, keepdims=True)
        if cache:
            return probs, (x, win1, z1, r, pooled, win2, z2, g)
        return probs

    def predict_proba(self, x):
        return self.forward(x)

    # ---- training (manual backprop, SGD + momentum)
    def _grads(self, x, y):
        probs, (xin, win1, z1, r, pooled, win2, z2, g) = self.forward(x, cache=True)
        n = len(y)
        loss = -np.log(probs[np.arange(n), y] + 1e-12).mean()
        d = probs.copy()
        d[np.arange(n), y] -= 1
        d /= n
        p = self.p
        gWd, gbd = g.T @ d, d.sum(0)
        dg = d @ p['Wd'].T                                          # (N,F2)
        h2, w2 = z2.shape[2], z2.shape[3]
        dz2 = (dg[:, :, None, None] / (h2 * w2)) * (z2 > 0)
        gW2 = np.einsum('nchwij,nfhw->fcij', win2, dz2, optimize=True)
        gb2 = dz2.sum((0, 2, 3))
        dxp = np.zeros((n, p['W2'].shape[1], h2 + 2, w2 + 2))
        for i in range(3):
            for j in range(3):
                dxp[:, :, i:i + h2, j:j + w2] += np.einsum('nfhw,fc->nchw', dz2, p['W2'][:, :, i, j], optimize=True)
        dpool = dxp[:, :, 1:-1, 1:-1]                               # (N,F1,h2,w2)
        mx = r.max(axis=(3, 5), keepdims=True)
        mask = (r == mx)
        mask = mask / mask.sum(axis=(3, 5), keepdims=True)
        dr = mask * dpool[:, :, :, None, :, None]
        n_, f, hh, _, ww, _ = r.shape
        da1 = np.zeros_like(z1)
        da1[:, :, :hh * 2, :ww * 2] = dr.reshape(n_, f, hh * 2, ww * 2)
        dz1 = da1 * (z1 > 0)
        gW1 = np.einsum('nchwij,nfhw->fcij', win1, dz1, optimize=True)
        gb1 = dz1.sum((0, 2, 3))
        return loss, {'W1': gW1, 'b1': gb1, 'W2': gW2, 'b2': gb2, 'Wd': gWd, 'bd': gbd}

    def fit(self, X, y, epochs=25, lr=0.05, batch=32, momentum=0.9, seed=0):
        X, y = np.asarray(X, dtype=np.float64), np.asarray(y)
        rng, vel, hist = np.random.default_rng(seed), {k: np.zeros_like(v) for k, v in self.p.items()}, []
        for _ in range(epochs):
            idx = rng.permutation(len(X))
            tot = 0.0
            for s in range(0, len(X), batch):
                b = idx[s:s + batch]
                loss, gr = self._grads(X[b], y[b])
                tot += loss * len(b)
                for k in self.p:
                    vel[k] = momentum * vel[k] - lr * gr[k]
                    self.p[k] += vel[k]
            hist.append(tot / len(X))
        return hist

    # ---- (de)serialisation: arrays only, no pickle
    def to_blob(self):
        buf = io.BytesIO()
        np.savez_compressed(buf, **self.p)
        return buf.getvalue()

    @classmethod
    def from_blob(cls, blob):
        z = np.load(io.BytesIO(blob), allow_pickle=False)
        return cls(params={k: z[k] for k in z.files})

    def mflops(self, h=16, w=16):
        f1, f2 = self.p['W1'].shape[0], self.p['W2'].shape[0]
        return round(2 * (h * w * 9 * f1 + (h // 2) * (w // 2) * 9 * f1 * f2) / 1e6, 3)


def synthetic_thermal_patches(n, size=16, seed=0):
    """Class 1 = person-sized warm blob; class 0 = noise / gradient / big warm rock / hot thin pipe / speckle. Values in K above ground."""
    r = np.random.default_rng(seed)
    X, y = np.zeros((n, size, size)), np.zeros(n, dtype=int)
    yy, xx = np.mgrid[0:size, 0:size]
    for i in range(n):
        im = r.normal(0, 0.35, (size, size)) + (r.normal(0, 0.8) * (xx - size / 2) / size + r.normal(0, 0.8) * (yy - size / 2) / size)
        cls = r.integers(0, 2)
        if cls == 1:
            s, cx, cy, amp = r.uniform(1.0, 2.2), r.uniform(4, size - 4), r.uniform(4, size - 4), r.uniform(4.0, 9.0)
            im += amp * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * s * s))
        else:
            kind = r.integers(0, 4)
            if kind == 1:                                            # big warm rock
                s, cx, cy = r.uniform(3.5, 6.0), r.uniform(3, size - 3), r.uniform(3, size - 3)
                im += r.uniform(2.0, 6.0) * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * s * s))
            elif kind == 2:                                          # hot thin pipe / road edge
                c = r.uniform(3, size - 3)
                im += r.uniform(3.0, 8.0) * np.exp(-((xx - c) ** 2) / (2 * 0.6 ** 2)) if r.random() < 0.5 else r.uniform(3.0, 8.0) * np.exp(-((yy - c) ** 2) / (2 * 0.6 ** 2))
            elif kind == 3:                                          # single hot pixel speckle
                im[r.integers(0, size), r.integers(0, size)] += r.uniform(3.0, 8.0)
        X[i], y[i] = im, cls
    return X, y
