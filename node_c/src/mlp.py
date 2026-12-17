"""
mlp.py — NumPy 만으로 구현한 다층 퍼셉트론(MLP)
===============================================
구조   : 입력 → [Linear → ReLU] × (은닉층 수) → Linear → Softmax
손실   : 교차 엔트로피 (Cross-Entropy)
최적화 : 미니배치 확률적 경사하강법 (SGD, 모멘텀 선택)
초기화 : He 초기화  W ~ N(0, 2/fan_in)

역전파 핵심 식 (출력층 Softmax + CE 를 묶으면 매우 간단해진다)
    dZ_L = (P - Y) / N
    dW_l = A_{l-1}^T · dZ_l,   db_l = Σ dZ_l
    dA_{l-1} = dZ_l · W_l^T,   dZ_{l-1} = dA_{l-1} ⊙ 1[Z_{l-1} > 0]   (ReLU 미분)
"""
import numpy as np


class MLP:
    def __init__(self, sizes, seed=0):
        """sizes 예: [24, 32, 16, 4]  →  입력 24, 은닉 32·16, 출력 4"""
        rng = np.random.default_rng(seed)
        self.sizes = list(sizes)
        self.W = [rng.normal(0, np.sqrt(2 / m), (m, n)) for m, n in zip(sizes[:-1], sizes[1:])]
        self.b = [np.zeros(n) for n in sizes[1:]]
        self.vW = [np.zeros_like(w) for w in self.W]
        self.vb = [np.zeros_like(b) for b in self.b]
        self.mu = 0.0      # 입력 표준화 파라미터 (fit 에서 설정)
        self.sd = 1.0

    # ---------------- 순전파 ----------------
    @staticmethod
    def softmax(z):
        z = z - z.max(axis=1, keepdims=True)      # 수치 안정성 (overflow 방지)
        e = np.exp(z)
        return e / e.sum(axis=1, keepdims=True)

    def forward(self, X):
        A = [X]
        Z = []
        for i, (w, b) in enumerate(zip(self.W, self.b)):
            z = A[-1] @ w + b
            Z.append(z)
            A.append(self.softmax(z) if i == len(self.W) - 1 else np.maximum(0, z))
        return Z, A

    def predict_proba(self, X):
        X = (np.atleast_2d(X) - self.mu) / self.sd
        return self.forward(X)[1][-1]

    def predict(self, X):
        return self.predict_proba(X).argmax(axis=1)

    # ---------------- 역전파 ----------------
    def backward(self, Z, A, Y):
        n = Y.shape[0]
        dZ = (A[-1] - Y) / n                      # Softmax + CE 의 기울기
        gW, gb = [], []
        for l in range(len(self.W) - 1, -1, -1):
            gW.insert(0, A[l].T @ dZ)
            gb.insert(0, dZ.sum(axis=0))
            if l > 0:
                dA = dZ @ self.W[l].T
                dZ = dA * (Z[l - 1] > 0)          # ReLU 미분
        return gW, gb

    # ---------------- 학습 ----------------
    def fit(self, X, y, epochs=200, lr=0.05, batch=32, momentum=0.9,
            l2=1e-4, X_val=None, y_val=None, verbose=20, seed=0):
        rng = np.random.default_rng(seed)
        self.mu = X.mean(axis=0)
        self.sd = X.std(axis=0) + 1e-9
        Xn = (X - self.mu) / self.sd
        k = self.sizes[-1]
        Y = np.eye(k)[y]                          # one-hot
        hist = []
        for ep in range(1, epochs + 1):
            idx = rng.permutation(len(y))
            for s in range(0, len(y), batch):
                bi = idx[s: s + batch]
                Z, A = self.forward(Xn[bi])
                gW, gb = self.backward(Z, A, Y[bi])
                for i in range(len(self.W)):
                    gW[i] += l2 * self.W[i]       # L2 정규화(가중치 감쇠)
                    self.vW[i] = momentum * self.vW[i] - lr * gW[i]
                    self.vb[i] = momentum * self.vb[i] - lr * gb[i]
                    self.W[i] += self.vW[i]
                    self.b[i] += self.vb[i]
            P = self.forward(Xn)[1][-1]
            loss = -np.mean(np.log(P[np.arange(len(y)), y] + 1e-12))
            acc = np.mean(P.argmax(1) == y)
            vacc = np.mean(self.predict(X_val) == y_val) if X_val is not None else np.nan
            hist.append((loss, acc, vacc))
            if verbose and (ep % verbose == 0 or ep == 1):
                print(f"epoch {ep:4d} | loss {loss:.4f} | train acc {acc * 100:6.2f}% | val acc {vacc * 100:6.2f}%")
        return np.array(hist)

    def n_params(self):
        return sum(w.size + b.size for w, b in zip(self.W, self.b))

    # ---------------- 저장/불러오기 ----------------
    def save(self, path, classes=None):
        d = {"sizes": np.array(self.sizes), "mu": self.mu, "sd": self.sd}
        for i, (w, b) in enumerate(zip(self.W, self.b)):
            d[f"W{i}"], d[f"b{i}"] = w, b
        if classes is not None:
            d["classes"] = np.array(classes)
        np.savez(path, **d)

    @classmethod
    def load(cls, path):
        d = np.load(path)
        m = cls(d["sizes"].tolist())
        m.W = [d[f"W{i}"] for i in range(len(m.W))]
        m.b = [d[f"b{i}"] for i in range(len(m.b))]
        m.mu, m.sd = d["mu"], d["sd"]
        classes = d["classes"].tolist() if "classes" in d else None
        return m, classes
