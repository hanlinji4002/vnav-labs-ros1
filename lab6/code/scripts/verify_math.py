#!/usr/bin/env python3
"""Numeric check of the D1 (RANSAC iterations) and D2 (2-point solver + RANSAC) answers."""
import numpy as np

rng = np.random.default_rng(0)

# D1: expected iterations 1/(1-eps)^s and iterations for 99 % confidence
for s in (5, 8, 2):
    for eps in (0.1, 0.3, 0.5):
        w = (1 - eps) ** s
        n99 = int(np.ceil(np.log(0.01) / np.log(1 - w)))
        sim = rng.geometric(w, 200000).mean()
        print('D1 s=%d eps=%.1f: 1/w = %.2f (simulated %.2f), N(99%%) = %d' % (s, eps, 1 / w, sim, n99))


def rot(axis, ang):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def make_data(n, R, t, noise=0.0):
    """Points in front of both cameras, bearings f1 (camera 1) and f2 (camera 2), p1 = R p2 + t."""
    p1 = np.c_[rng.uniform(-3, 3, (n, 2)), rng.uniform(2, 10, n)]
    p2 = (p1 - t) @ R  # R^T (p1 - t)
    f1 = p1 / np.linalg.norm(p1, axis=1, keepdims=True)
    f2 = p2 / np.linalg.norm(p2, axis=1, keepdims=True)
    if noise:
        f1 += rng.normal(0, noise, f1.shape)
        f1 /= np.linalg.norm(f1, axis=1, keepdims=True)
    return f1, f2


def depths(t, R, f1, f2):
    n = np.cross(f1, f2 @ R.T)
    nn = (n * n).sum(1)
    l1 = (np.cross(t, f2 @ R.T) * n).sum(1) / nn
    l2 = (np.cross(t, f1) * n).sum(1) / nn
    return l1, l2


def two_point(R, f1, f2):
    """Minimal solver: t = n1 x n2, sign by positive depths."""
    n = np.cross(f1, f2 @ R.T)
    t = np.cross(n[0], n[1])
    if np.linalg.norm(t) < 1e-12:
        return None
    t /= np.linalg.norm(t)
    l1, l2 = depths(t, R, f1, f2)
    if np.all(l1 > 0) and np.all(l2 > 0):
        return t
    if np.all(l1 < 0) and np.all(l2 < 0):
        return -t
    return None


# D2a: noise-free, the two-point solver recovers the unit translation exactly
errs = []
for _ in range(1000):
    R = rot(rng.normal(size=3), rng.uniform(-0.5, 0.5))
    t = rng.normal(size=3)
    f1, f2 = make_data(2, R, t)
    te = two_point(R, f1, f2)
    errs.append(np.linalg.norm(te - t / np.linalg.norm(t)))
print('D2a 1000 random problems: max |t_est - t/|t|| = %.2e' % max(errs))

# D2a: with depths l1 f1 = l2 R f2 + t, the formulas for l1, l2 give back the true depths
R = rot(np.array([0.3, 1.0, -0.2]), 0.4)
t = np.array([0.5, -0.2, 0.3])
p1 = np.array([[1.0, 0.5, 5.0]])
p2 = (p1 - t) @ R
l1, l2 = depths(t, R, p1 / np.linalg.norm(p1), p2 / np.linalg.norm(p2))
print('D2a depths: l1 %.6f (true %.6f), l2 %.6f (true %.6f)' % (l1[0], np.linalg.norm(p1), l2[0], np.linalg.norm(p2)))

# D2b: RANSAC with 50 % outliers, 0.5 px noise (f = 415.7), then least squares on the inliers
f = 415.69
R = rot(np.array([0.1, 1.0, 0.2]), 0.05)
t = np.array([0.2, 0.05, 0.1])
f1, f2 = make_data(400, R, t, noise=0.5 / f)
out = rng.random(400) < 0.5
f2[out] = rng.normal(size=(out.sum(), 3))
f2[out] *= np.sign(f2[out, 2:3])
f2 /= np.linalg.norm(f2, axis=1, keepdims=True)
tau = np.sin(np.arctan(1.5 / f))
best, k, K = np.zeros(400, bool), 0, np.inf
while k < K:
    k += 1
    i, j = rng.choice(400, 2, replace=False)
    te = two_point(R, f1[[i, j]], f2[[i, j]])
    if te is None:
        continue
    e = np.cross(te, f2 @ R.T)
    res = np.abs((f1 * e).sum(1)) / np.linalg.norm(e, axis=1)
    l1, l2 = depths(te, R, f1, f2)
    inl = (res < tau) & (l1 > 0) & (l2 > 0)
    if inl.sum() > best.sum():
        best, w = inl, inl.mean()
        K = np.log(0.01) / np.log(1 - w * w)
A = np.cross(f1[best], f2[best] @ R.T)
tl = np.linalg.svd(A)[2][-1]
l1, _ = depths(tl, R, f1[best], f2[best])
tl = tl if np.median(l1) > 0 else -tl
print('D2b RANSAC: %d iterations, %d inliers (true %d, wrong %d), |t_est - t/|t|| = %.4f'
      % (k, best.sum(), (~out).sum(), (best & out).sum(), np.linalg.norm(tl - t / np.linalg.norm(t))))
