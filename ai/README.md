# PRUDENCE AI planner: data, training, export

The AI planner is a small neural network that imitates the trusted planner. It
runs on QNX in plain C (`qnx/lib/mlp.c`) as the untrusted `ai_planner` process.
Every path it suggests is checked by the `verifier` before the rover moves.

The trained weights are in the repository (`qnx/lib/mlp_weights.h`). You only
need this page to retrain.

## Pipeline

Run in WSL or Linux from the repository root. Python needs PyTorch and NumPy.

```sh
# 1. Worlds: export simulator terrain (heights, terrain types, rocks), one file
#    per seed; repeat with --scenario=<type> for each terrain type you want
<godot> --headless --path sim -- --scenario=dunes --export-worlds=<dir> --export-from=1 --export-count=20

# 2. Dataset: partial maps as the rover would see them, labelled by the expert
#    (the verifier's planner with margins); DAgger adds the states the network
#    itself reaches
make -C qnx aigen aieval
qnx/out/host/aigen  gen    -n 80000 -s 31 -m 2 -w <dir> -o ai/data/train.bin
qnx/out/host/aigen  gen    -n 8000  -s 32 -m 2 -w <dir> -o ai/data/val.bin
qnx/out/host/aieval dagger -n 30000 -s 33 -m 2 -w <dir> -o ai/data/dagger1.bin

# 3. Train (CPU, a few minutes) and export qnx/lib/mlp_weights.h + mlp_testvec.h
python ai/train.py --epochs 40 --h1 256 --h2 128 --dropout 0.1 --wd 1e-3

# 4. Check that the C network matches PyTorch, then evaluate on unseen worlds
make -C qnx test
make -C qnx aieval && qnx/out/host/aieval eval -n 2000 -s 998 -m 1
```

`-m` picks the worlds: 0 simulator worlds only (`-w`), 1 synthetic only, 2 a
mix. Run `aigen` with no arguments for the full usage.

## Network

Input (`qnx/lib/aifeat.c`, the same code for training and on QNX): a 20 x 16
grid of 0.5 m cells in front of the rover, rotated to its heading, with three
channels (blocked fraction, unknown fraction, terrain risk), plus the goal
direction and distance: 964 numbers.

Output: 8 waypoints, 0.75 m apart, in the rover frame.

Layers: 964-256-128-16, ReLU. Trained by behaviour cloning on 220 000 samples
(80 000 expert, 140 000 DAgger).

## Result

Share of paths the verifier accepts, on cases not used in training (verified
with the same `qnx/lib/verify.c` the rover uses):

| test set | straight line | AI | expert planner |
|---|---:|---:|---:|
| 140 held-out simulator worlds, 2800 cases | 45.2% | 74.7% | 78.8% |
| 2000 synthetic worlds | 51.1% | 69.8% | 80.7% |

Rejected paths are never driven: the verified A* route is followed instead,
or the rover stops.
