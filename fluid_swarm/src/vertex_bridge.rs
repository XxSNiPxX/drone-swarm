//! Wire types for broadcasting swarm state over Tashi Vertex consensus.

use serde::{Deserialize, Serialize};
use crate::command::Command;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum SwarmMessage {
    SwarmCommand { cmd: Command },
    SwarmSnapshot { step: u32, agents: Vec<AgentSnapshot> },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AgentSnapshot {
    pub id: u32,
    pub x: f32,
    pub y: f32,
    pub vx: f32,
    pub vy: f32,
    pub group: usize,
}

impl SwarmMessage {
    pub fn to_bytes(&self) -> Vec<u8> {
        serde_json::to_vec(self).expect("SwarmMessage serialization failed")
    }

    pub fn from_bytes(data: &[u8]) -> Option<Self> {
        serde_json::from_slice(data).ok()
    }
}
