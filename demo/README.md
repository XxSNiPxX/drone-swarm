# DEMO — Fleet Orchestrator
#
# Distributed drone swarm with real-time physics and consensus.
# Visualized in a web dashboard.
#
# ------------------------------------------------------------
# OVERVIEW
# ------------------------------------------------------------
# - Each drone runs as an independent process
# - State is synchronized using Tashi Vertex consensus
# - Physics runs locally on every node
# - Web UI aggregates and visualizes system state
#
# ------------------------------------------------------------
# QUICK START
# ------------------------------------------------------------
# cd drone-swarm
#
# export LD_LIBRARY_PATH=$(dirname $(find target -name "libtashi-vertex.so" | head -1)):$LD_LIBRARY_PATH
#
# Run demo (default 2 drones):
# cargo run -p demo
#
# Run with more drones:
# cargo run -p demo -- -n 5
#
# Open:
# http://localhost:3000
#
# ------------------------------------------------------------
# WHAT HAPPENS
# ------------------------------------------------------------
# - N node processes are spawned
# - Each node:
#   - simulates physics locally
#   - participates in consensus
#   - emits JSON events
# - UI subscribes via SSE and renders:
#   - positions
#   - forces
#   - network state
#   - logs
#
# ------------------------------------------------------------
# COMMANDS
# ------------------------------------------------------------
# circle 120
# split 3
# merge
# flock
# spread 2
#
# Commands propagate via consensus → all nodes apply them.
#
# ------------------------------------------------------------
# WHAT TO VERIFY
# ------------------------------------------------------------
# Consensus:
# - step increases continuously
# - consensus_peers ≈ N - 1
#
# Heartbeat:
# - Heartbeat every ~800ms
#
# Physics:
# - fluid: smooth motion, non-zero forces
# - rigid: straight-line motion
#
# Commands:
# - one command → all nodes react
#
# Failure:
# - kill node → STALE after ~10s
#
# Recovery:
# - restart → RECOVERY + resync
#
# ------------------------------------------------------------
# API
# ------------------------------------------------------------
# curl http://localhost:3000/state
# curl http://localhost:3000/logs
# curl http://localhost:3000/wire
#
# curl -X POST http://localhost:3000/cmd \
#   -H "Content-Type: application/json" \
#   -d '{"cmd":"circle 120"}'
#
# curl -X POST http://localhost:3000/kill/0
# curl -X POST http://localhost:3000/restart/0
#
# ------------------------------------------------------------
# STREAM
# ------------------------------------------------------------
# curl -N http://localhost:3000/events
#
# Events:
# - state
# - log
# - wire
#
# ------------------------------------------------------------
# CORE IDEA
# ------------------------------------------------------------
# Each node:
# - computes locally
# - syncs via consensus
# - reconstructs global swarm state
#
# This is a distributed dynamical system, not just a simulation.
