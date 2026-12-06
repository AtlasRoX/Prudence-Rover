# PRUDENCE AI planner: data, training, export

The AI planner is a small MLP that imitates the trusted A* planner. It runs
on QNX in plain C (`qnx/lib/mlp.c`) as the untrusted `ai_planner` process.
Every path it suggests is checked by the `verifier` before the rover moves.

```sh
# 1. Dataset (WSL/Linux, a few seconds): random worlds, partial maps, A* labels
make -C qnx aigen
qnx/out/host/aigen gen -n 60000 -s 1 -o ai/data/train.bin
qnx/out/host/aigen gen -n 6000  -s 2 -o ai/data/val.bin

# 2. Train (PyTorch, CPU, under a minute) and export qnx/lib/mlp_weights.h
python ai/train.py

# 3. Check: the C network matches PyTorch, then compare planners offline
make -C qnx test
make -C qnx aieval && qnx/out/host/aieval eval -n 3000 -s 99
```

Inputs: a 20 x 16 grid in front of the rover (0.5 m cells, blocked and
unknown fractions) plus the goal direction and distance, 644 numbers.
Outputs: 8 waypoints, 0.75 m apart, in the rover frame. Features are built
by `qnx/lib/aifeat.c` for both training and inference.

Offline result (3000 unseen cases, verified with the same `lib/verify.c`):

| planner | accepted by the verifier |
|---|---|
| naive straight line | 61.5% |
| MLP (this network) | 71.7% |
| A* (the teacher) | 79.1% |

Rejected paths are replaced by the verified A* fallback, or the rover stops.
