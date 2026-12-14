"""Seeded, simulation-time agnostic inter-agent transport model.

This module is intentionally not wired into ROS 2 in v0.3. An orchestrator must
supply agent positions and simulation timestamps and schedule due deliveries.
Flight control/telemetry never goes through this layer.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import random

@dataclass(frozen=True)
class Packet:
    sender: str
    receiver: str
    payload: bytes
    sent_at_s: float

@dataclass(frozen=True)
class Delivery:
    packet: Packet
    deliver_at_s: float
    dropped_reason: str | None

class CommunicationBackend:
    def transmit(self, packet: Packet, sender_xyz, receiver_xyz) -> Delivery:
        raise NotImplementedError

class IdealBackend(CommunicationBackend):
    def transmit(self, packet: Packet, sender_xyz, receiver_xyz) -> Delivery:
        return Delivery(packet, packet.sent_at_s, None)

class DistanceLossBackend(CommunicationBackend):
    """Simple range/loss/latency model, not an RF-accurate PHY simulator."""
    def __init__(self, range_m=100.0, loss_probability=0.05, latency_ms=80.0,
                 jitter_ms=10.0, bytes_per_second=20000.0, seed=42):
        if not all(math.isfinite(v) for v in (range_m,loss_probability,latency_ms,jitter_ms,bytes_per_second)):
            raise ValueError('All parameters must be finite')
        if range_m <= 0 or not 0 <= loss_probability <= 1 or min(latency_ms,jitter_ms) < 0 or bytes_per_second <= 0:
            raise ValueError('Invalid communication parameters')
        self.range_m=range_m
        self.loss_probability=loss_probability
        self.latency_ms=latency_ms
        self.jitter_ms=jitter_ms
        self.bytes_per_second=bytes_per_second
        self.random=random.Random(seed)
        self.next_free_at={}

    def transmit(self, packet: Packet, sender_xyz, receiver_xyz) -> Delivery:
        if len(sender_xyz) != 3 or len(receiver_xyz) != 3:
            raise ValueError('Expected XYZ positions')
        if not isinstance(packet.payload, bytes) or not math.isfinite(packet.sent_at_s):
            raise ValueError('Packet payload must be bytes and timestamp finite')
        distance=math.dist(sender_xyz,receiver_xyz)
        if not math.isfinite(distance):
            raise ValueError('Position must be finite')
        if distance > self.range_m:
            return Delivery(packet, packet.sent_at_s, 'out_of_range')
        if self.random.random() < self.loss_probability:
            return Delivery(packet, packet.sent_at_s, 'random_loss')
        # Simple shared sender-side queue: throughput constrains available airtime.
        start=max(packet.sent_at_s,self.next_free_at.get(packet.sender,packet.sent_at_s))
        service_s=len(packet.payload)/self.bytes_per_second
        self.next_free_at[packet.sender]=start+service_s
        delay=max(0.0, self.latency_ms+self.random.uniform(-self.jitter_ms,self.jitter_ms))/1000.0
        return Delivery(packet, start+service_s+delay, None)
