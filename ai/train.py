"""Train the PRUDENCE AI planner by behaviour cloning, export it to C.

Data comes from qnx/tools/aigen.c (`make -C qnx aigen`, then
`qnx/out/host/aigen gen -n 60000 -s 1 -o ai/data/train.bin` and the same
with -n 6000 -s 2 for ai/data/val.bin). The labels are the trusted
risk-aware planner's paths on partial maps (with extra margins, and only
ones the verifier accepts), so the network learns to imitate it. Any
ai/data/dagger*.bin files (`aigen dagger`, on-policy states) are added.
It will still be wrong sometimes; the verifier on QNX is what makes the
rover safe, not this network.

Writes:
  qnx/lib/mlp_weights.h   weights for lib/mlp.c (plain C, no runtime)
  qnx/lib/mlp_testvec.h   one input and the expected output, for tests/test_mlp.c

Usage: python ai/train.py [--epochs 30] [--h1 128] [--h2 64]
"""
import argparse
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "ai" / "data"
LIB = ROOT / "qnx" / "lib"

ROWS, COLS, NCH, NGOAL = 20, 16, 3, 4  # must match qnx/lib/aifeat.h


def load(path):
    raw = np.fromfile(path, dtype=np.int32, count=4)
    magic, nin, nout, count = (int(v) for v in raw)
    assert magic == 0x53445250, f"{path}: not an aigen dataset"
    assert nin == NCH * ROWS * COLS + NGOAL, f"{path}: {nin} inputs, aifeat.h changed?"
    data = np.fromfile(path, dtype=np.float32, offset=16).reshape(count, nin + nout)
    return torch.from_numpy(data[:, :nin].copy()), torch.from_numpy(data[:, nin:].copy())


def mirror(x, y):
    """Left-right mirror: flip the grid columns, the goal's lateral part and
    every waypoint's y. Doubles the data and removes any left/right bias."""
    plane = ROWS * COLS
    g = x[:, :NCH * plane].reshape(-1, NCH, ROWS, COLS).flip(3).reshape(-1, NCH * plane)
    goal = x[:, NCH * plane:].clone()
    goal[:, 1] = -goal[:, 1]
    y2 = y.clone()
    y2[:, 1::2] = -y2[:, 1::2]
    return torch.cat([g, goal], 1), y2


def c_array(name, t):
    a = t.detach().cpu().numpy().astype(np.float32)
    dims = "".join(f"[{d}]" for d in a.shape)
    rows = a.reshape(-1, a.shape[-1]) if a.ndim == 2 else a.reshape(1, -1)
    lines = []
    for row in rows:
        chunks = [", ".join(f"{v:.8e}f" for v in row[i:i + 6]) for i in range(0, row.size, 6)]
        body = ",\n     ".join(chunks)
        lines.append(f"    {{{body}}}," if a.ndim == 2 else f"    {body},")
    return f"static const float {name}{dims} = {{\n" + "\n".join(lines) + "\n};\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--h1", type=int, default=128)
    ap.add_argument("--h2", type=int, default=64)
    ap.add_argument("--batch", type=int, default=256)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--wd", type=float, default=1e-4)
    ap.add_argument("--dropout", type=float, default=0.0)
    args = ap.parse_args()
    torch.manual_seed(args.seed)

    xt, yt = load(DATA / "train.bin")
    xv, yv = load(DATA / "val.bin")
    for extra in sorted(DATA.glob("dagger*.bin")):   # on-policy states (aigen dagger)
        xd, yd = load(extra)
        print(f"+ {len(xd)} on-policy samples from {extra.name}")
        xt, yt = torch.cat([xt, xd]), torch.cat([yt, yd])
    xm, ym = mirror(xt, yt)
    xt, yt = torch.cat([xt, xm]), torch.cat([yt, ym])
    nin, nout = xt.shape[1], yt.shape[1]
    print(f"train {len(xt)} (with mirrored copies), val {len(xv)}, {nin} -> {args.h1} -> {args.h2} -> {nout}")

    net = nn.Sequential(nn.Linear(nin, args.h1), nn.ReLU(), nn.Dropout(args.dropout),
                        nn.Linear(args.h1, args.h2), nn.ReLU(), nn.Dropout(args.dropout),
                        nn.Linear(args.h2, nout))
    opt = torch.optim.AdamW(net.parameters(), lr=args.lr, weight_decay=args.wd)
    steps = args.epochs * ((len(xt) + args.batch - 1) // args.batch)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=args.lr, total_steps=steps)
    loss_fn = nn.MSELoss()

    t0 = time.time()
    best, best_state = 1e9, None
    for ep in range(args.epochs):
        net.train()
        perm = torch.randperm(len(xt))
        total = 0.0
        for i in range(0, len(xt), args.batch):
            idx = perm[i:i + args.batch]
            loss = loss_fn(net(xt[idx]), yt[idx])
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            total += loss.item() * len(idx)
        net.eval()
        with torch.no_grad():
            pv = net(xv)
            val = loss_fn(pv, yv).item()
            # mean waypoint error in metres (outputs are scaled by 1/6)
            err = (pv - yv).reshape(-1, nout // 2, 2).norm(dim=2).mean().item() * 6.0
        if val < best:
            best, best_state = val, {k: v.clone() for k, v in net.state_dict().items()}
        print(f"epoch {ep + 1:2d}  train {total / len(xt):.5f}  val {val:.5f}  waypoint error {err:.2f} m")
    assert best_state is not None
    net.load_state_dict(best_state)
    print(f"trained in {time.time() - t0:.0f} s, best val {best:.5f}")

    with torch.no_grad():
        err = (net(xv) - yv).reshape(-1, nout // 2, 2).norm(dim=2).mean().item() * 6.0
    info = (f"MLP {nin}-{args.h1}-{args.h2}-{nout}, behaviour cloning of the risk-aware planner + DAgger, "
            f"{len(xt)} samples, val waypoint error {err:.2f} m")
    lin = [m for m in net if isinstance(m, nn.Linear)]   # dropout is training only
    W = [m.weight for m in lin]
    B = [m.bias for m in lin]
    out = ["/* Generated by ai/train.py. Do not edit. */",
           "#ifndef PRUDENCE_MLP_WEIGHTS_H", "#define PRUDENCE_MLP_WEIGHTS_H", "",
           f"#define MLP_NIN  {nin}", f"#define MLP_H1   {args.h1}", f"#define MLP_H2   {args.h2}",
           f"#define MLP_NOUT {nout}", f'#define MLP_INFO "{info}"', ""]
    for i in range(3):
        out.append(c_array(f"W{i + 1}", W[i]))
        out.append(c_array(f"B{i + 1}", B[i]))
    out.append("#endif")
    (LIB / "mlp_weights.h").write_text("\n".join(out) + "\n", newline="\n")

    with torch.no_grad():
        x0 = xv[:1]
        y0 = net(x0) * 6.0
    vec = ["/* Generated by ai/train.py: one input and the network's output (metres). */",
           c_array("MLP_TEST_IN", x0[0]), c_array("MLP_TEST_OUT", y0[0])]
    (LIB / "mlp_testvec.h").write_text("\n".join(vec), newline="\n")
    print("wrote", LIB / "mlp_weights.h", "and mlp_testvec.h")
    print(info)


if __name__ == "__main__":
    main()
