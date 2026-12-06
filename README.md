# PRUDENCE: Zero-Trust Autonomous Rover on QNX 8.0

**P**rovably **R**eal-time **U**nmanned **D**river **E**nforcing **N**avigation **C**onstraints **E**verywhere

The AI may suggest a path, but it can never drive. A small, trusted, real-time QNX core
verifies every AI path against 3D obstacle data and safety limits before the rover moves.
If no path can be proven safe, the rover stops.

Status: work in progress (QNX Global Hackathon 2026). Build instructions will follow.

## Layout

| Folder | Contents |
|--------|----------|
| `qnx/` | C processes that run on QNX 8.0 (perception, ai_planner, verifier, motor_rm, supervisor) |
| `sim/` | Godot 4 simulator (terrain, rover, depth sensor, overlay) |
| `ai/` | Python dataset generation and training; exports `weights.h` |
| `scripts/` | Build, image and run helpers |
| `docs/` | Architecture diagram and codelab |

## License

MIT. See [LICENSE](LICENSE).
