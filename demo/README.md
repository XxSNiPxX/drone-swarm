# demo

Fleet orchestrator with web dashboard at http://localhost:3000.

## Quick start (web UI)

```bash
cd drone-swarm
export LD_LIBRARY_PATH=$(dirname $(find target -name "libtashi-vertex.so" | head -1)):$LD_LIBRARY_PATH

# 2 drones (default)
cargo run -p demo

# 5 drones
cargo run -p demo -- -n 5
```

Browser opens automatically. If not, go to http://localhost:3000.

## Manual testing (no UI, two terminals)

```bash
cd drone-swarm
export LD_LIBRARY_PATH=$(dirname $(find target -name "libtashi-vertex.so" | head -1)):$LD_LIBRARY_PATH
cargo build -p node

# Generate fleet config
target/debug/node gen-config -n 2 -p 9000 -o fleet.json

# Terminal 1
target/debug/node run --config fleet.json --index 0

# Terminal 2
target/debug/node run --config fleet.json --index 1
```

You should see JSON lines flowing with `ev:"pos"`, `ev:"physics"`, `ev:"wire"`.
Type commands on stdin: `circle 120`, `split 3`, `merge`, `flock`, `role carrier`.

## Manual testing (original warmup format, two terminals)

```bash
cargo build -p node

# Generate two keypairs
target/debug/node gen-key   # → SECRET_A, PUBKEY_A
target/debug/node gen-key   # → SECRET_B, PUBKEY_B

# Terminal 1
target/debug/node run --config fleet.json --index 0

# Terminal 2
target/debug/node run --config fleet.json --index 1
```

## What to verify

1. **Consensus establishing**: look for `step` incrementing in physics events
2. **Heartbeats**: `ev:"wire"` with `msg_type:"Heartbeat"` every ~800ms
3. **Physics**: force vectors (fx, fy) should be non-zero and opposite between nodes
4. **Commands**: type `circle 120` in one terminal, both nodes react
5. **Stale detection**: kill one terminal (Ctrl+C), the other logs `[STALE]` after 10s
6. **Recovery**: restart the killed node, the other logs `[RECOVERY]`

## Web UI tabs

### Swarm
Canvas visualization, drone list with kill/restart buttons, command bar.
Green dots = drones. Click a drone to select it in the inspector.

### Network
Wire messages (↑ sent, ↓ received, • local physics).
Filter by message type: Heartbeat, Hello, Cmd, Physics.
Node inspector shows selected drone's physics state + peers with distances.

### Debug
Per-node connection cards: port, consensus status, position, velocity, force.
Warmup checklist with ✅/❌ for each of the 6 requirements.
Yellow "WAITING FOR CONSENSUS" banner until first consensus event.

## API endpoints (for scripting)

```bash
# Get all drone states
curl http://localhost:3000/state | python3 -m json.tool

# Get logs
curl http://localhost:3000/logs | python3 -m json.tool

# Get wire messages
curl http://localhost:3000/wire | python3 -m json.tool

# Send a command
curl -X POST http://localhost:3000/cmd -H 'Content-Type: application/json' -d '{"cmd":"circle 120"}'

# Kill drone 0
curl -X POST http://localhost:3000/kill/0

# Restart drone 0
curl -X POST http://localhost:3000/restart/0
```

## SSE stream (for custom UIs)

```bash
curl -N http://localhost:3000/events
```

Returns JSON objects with `type: "state"`, `type: "log"`, or `type: "wire"`.
