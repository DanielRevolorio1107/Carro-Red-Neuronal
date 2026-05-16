import numpy as np
import csv

DIST_MAX = 80.0
N_HIDDEN = 12
LR = 0.04
BATCH = 64
EPOCHS = 6000
SEED = 123
CSV_PATH = 'datos.csv'

raw = []
with open(CSV_PATH) as f:
    r = csv.DictReader(f)
    for row in r:
        raw.append([
            float(row['d_frente']),
            float(row['d_izq']),
            float(row['d_der']),
            float(row['vel_izq']),
            float(row['vel_der']),
        ])
data = np.array(raw)

X = data[:, :3] / DIST_MAX
y = data[:, 3:5]

np.random.seed(SEED)
W1 = np.random.randn(3, N_HIDDEN) * 0.6
b1 = np.zeros(N_HIDDEN)
W2 = np.random.randn(N_HIDDEN, 2) * 0.6
b2 = np.zeros(2)

n = len(X)
best_loss = float('inf')
best_weights = None

for ep in range(EPOCHS):
    idx = np.random.permutation(n)
    Xs, ys = X[idx], y[idx]
    total = 0.0
    nb = 0
    for i in range(0, n, BATCH):
        xb = Xs[i:i+BATCH]
        yb = ys[i:i+BATCH]

        z1 = xb @ W1 + b1
        a1 = np.tanh(z1)
        z2 = a1 @ W2 + b2
        a2 = np.tanh(z2)

        loss = np.mean((a2 - yb) ** 2)
        total += loss
        nb += 1

        m = xb.shape[0]
        d2 = 2 * (a2 - yb) / m * (1 - a2 ** 2)
        d1 = (d2 @ W2.T) * (1 - a1 ** 2)

        W2 -= LR * (a1.T @ d2)
        b2 -= LR * d2.sum(0)
        W1 -= LR * (xb.T @ d1)
        b1 -= LR * d1.sum(0)

    avg = total / nb
    if avg < best_loss:
        best_loss = avg
        best_weights = (W1.copy(), b1.copy(), W2.copy(), b2.copy())
    if ep % 500 == 0 or ep == EPOCHS - 1:
        print(f"Epoch {ep:4d}  loss = {avg:.5f}")

W1, b1, W2, b2 = best_weights
print(f"\nMejor loss: {best_loss:.5f}\n")

print("HIDDEN_WEIGHTS = [")
for row in W1:
    print(f"    [{', '.join(f'{v:.5f}' for v in row)}],")
print("]")
print(f"HIDDEN_BIAS = [{', '.join(f'{v:.5f}' for v in b1)}]")
print("OUTPUT_WEIGHTS = [")
for row in W2:
    print(f"    [{', '.join(f'{v:.5f}' for v in row)}],")
print("]")
print(f"OUTPUT_BIAS = [{', '.join(f'{v:.5f}' for v in b2)}]")