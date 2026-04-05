# drone-swarm

Decentralized fluid swarm coordination over Tashi Vertex consensus.
Each drone is a real Vertex node. 30 drones form, split, merge, and recover — all through consensus.

## Quick start

```bash
cd drone-swarm
export LD_LIBRARY_PATH=$(dirname $(find target -name "libtashi-vertex.so" | head -1)):$LD_LIBRARY_PATH
cargo run -p demo           # launches 10 drones + opens browser dashboard
cargo run -p demo -- -n 30  # 30 drones
```

Dashboard opens at **http://localhost:3000**

## Architecture

```
                 ┌──────────────────┐
                 │   demo (web UI)  │  http://localhost:3000
                 │   - Canvas viz   │  - SSE real-time updates
                 │   - Drone cards  │  - Kill/restart buttons
                 │   - Log panel    │  - Command bar
                 └────────┬─────────┘
                          │ spawns N processes, reads stdout JSON
            ┌─────────────┼─────────────────┐
            │             │                 │
       ┌────┴────┐  ┌────┴────┐       ┌────┴────┐
       │ node 0  │  │ node 1  │  ...  │ node N  │
       │ drone 0 │  │ drone 1 │       │ drone N │
       └────┬────┘  └────┬────┘       └────┬────┘
            │             │                 │
            └─────────────┴─────────────────┘
                  Vertex consensus (UDP)
```

## Project structure

```
drone-swarm/
├── Cargo.toml              # workspace root
├── README.md               # this file
├── fluid_swarm/            # physics library
│   ├── README.md
│   └── src/                # Reynolds + Olfati-Saber + benchmarks
├── node/                   # single-drone binary
│   ├── README.md
│   └── src/main.rs         # gen-key, gen-config, run
└── demo/                   # fleet orchestrator + web UI
    ├── README.md
    └── src/main.rs         # axum server, process management
```

## Warmup requirements (all 6)

| # | Requirement | Implementation |
|---|-------------|----------------|
| 1 | Handshake | Each drone sends HELLO with position on startup |
| 2 | Heartbeats | Position broadcast every 2s through consensus |
| 3 | Replicated state | `{id, last_seen_ms, role, status}` per drone |
| 4 | Role trigger | `role carrier` mirrored to all peers in <1s |
| 5 | Stale detection | >10s without heartbeat → marked stale |
| 6 | Recovery | Kill with button, restart → recovery logged |

## Dashboard controls

**Buttons:** Circle, Split 3, Merge, Flock, Spread
**Custom command:** Type in the input box and press Enter or Send
**Kill drone:** Click the red "kill" button on any drone card
**Restart drone:** Click the green "restart" button on a dead drone
**Role change:** Type `role carrier` in the custom command box

## Demo recording (30-60s)

1. `cargo run -p demo -- -n 10`
2. Wait for all drones to show "ready" (green dots in browser)
3. Click **Circle** → watch 10 drones form a circle
4. Click **Split 3** → 3 groups separate
5. Click **kill** on drone 5 → dot disappears, other drones detect stale
6. Click **restart** on drone 5 → recovery, dot reappears
7. Click **Merge** → all rejoin

## Theory

Reynolds 1987 (flocking) + Olfati-Saber 2006 (potentials) + optimal control (cost minimization) + Hanada 2007 (split/merge).
Each drone computes forces from ALL neighbors, moves only itself, broadcasts via Vertex consensus.
