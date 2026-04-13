# NODE — Distributed Drone Process
#
# Single drone process combining:
# - local physics simulation
# - consensus networking (Tashi Vertex)
# - event emission (JSON lines)
#
# ------------------------------------------------------------
# MODES
# ------------------------------------------------------------
# Fluid (default):
# - Reynolds rules (separation, alignment, cohesion)
# - Olfati-Saber potential
# - collision avoidance
# - damping
#
# Rigid (--rigid):
# - proportional controller
# - straight-line movement
# - no avoidance
# - no interaction
#
# ------------------------------------------------------------
# CLI
# ------------------------------------------------------------
# node gen-key
#
# node gen-config -n 5 -p 9000 -o fleet.json
#
# node run --config fleet.json --index 0
# node run --config fleet.json --index 1
#
# ------------------------------------------------------------
# FLAGS
# ------------------------------------------------------------
# --join   → rejoin existing network
# --rigid  → use rigid controller
#
# ------------------------------------------------------------
# EXECUTION LOOP
# ------------------------------------------------------------
# Each node:
#
# 1. receives consensus messages (with timeout)
# 2. applies commands
# 3. runs physics steps
# 4. emits state events
# 5. sends heartbeat
#
# Important:
# - physics continues even if consensus stalls
#
# ------------------------------------------------------------
# MESSAGE TYPES
# ------------------------------------------------------------
# Hello        → initial discovery
# Heartbeat    → state sync
# Cmd          → commands
# RoleChange   → role updates
# Rejoin       → recovery
#
# ------------------------------------------------------------
# EVENTS EMITTED
# ------------------------------------------------------------
# pos       → position
# physics   → velocity, force, neighbors, consensus_peers
# wire      → tx / rx / local messages
# log       → debug info
# peer      → peer state
#
# ------------------------------------------------------------
# FAILURE HANDLING
# ------------------------------------------------------------
# - missing heartbeat → marked stale
# - node returns → recovery triggered
# - commands replayed on rejoin
#
# ------------------------------------------------------------
# KEY DISTINCTION
# ------------------------------------------------------------
# neighbors:
#   spatial proximity
#
# consensus_peers:
#   network connectivity
#
# These are independent systems.
#
# ------------------------------------------------------------
# PHYSICS MODEL
# ------------------------------------------------------------
# Fluid:
# - full swarm simulated locally
# - only own agent integrated
# - others updated from network
#
# Rigid:
# - direct movement to targets
# - no interaction forces
#
# ------------------------------------------------------------
# TIMING
# ------------------------------------------------------------
# Physics: ~60 Hz
# Heartbeat: ~800 ms
# Watchdog: ~3 s
# Stale detection: ~10 s
#
# ------------------------------------------------------------
# STRUCTURE
# ------------------------------------------------------------
# Each node maintains:
# - replicated global state
# - local control of one agent
#
# System behavior emerges from:
# - local physics
# - consensus sync
# - asynchronous updates
