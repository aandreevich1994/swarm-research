"""Local movement rules act on own state and received neighbor messages."""
from typing import Protocol

import local_avoidance


class LocalRules(Protocol):
    def blocker(self, agent_id, position, goal, neighbors, elapsed_s, *, ttl, priority, landing): ...


class YieldRules:
    def blocker(self, agent_id, position, goal, neighbors, elapsed_s, *, ttl, priority, landing):
        if neighbors is None:
            return 'communication_unavailable'
        if not neighbors:
            return 'no_fresh_neighbors'
        if landing:
            return local_avoidance.landing_blocker(position, neighbors, elapsed_s, ttl=ttl)
        return local_avoidance.decision(
            agent_id, position, goal, neighbors, elapsed_s, ttl=ttl, priority=priority
        )


RULES: dict[str, LocalRules] = {'yield': YieldRules()}


def select_local_rules(scenario):
    name = scenario.get('local_rules', 'yield')
    if not isinstance(name, str) or name not in RULES:
        raise ValueError(f'Unavailable local rules: {name!r}; available: {", ".join(RULES)}')
    return RULES[name] if scenario.get('avoidance') else None
