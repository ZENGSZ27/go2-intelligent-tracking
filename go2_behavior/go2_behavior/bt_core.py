"""Lightweight Behavior Tree primitives for deterministic 20 Hz ticking."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Callable, Dict, List


class NodeStatus(Enum):
    """Execution status returned by every Behavior Tree node on tick()."""

    SUCCESS = 'SUCCESS'
    RUNNING = 'RUNNING'
    FAILURE = 'FAILURE'


@dataclass
class Blackboard:
    """Shared mutable state passed across Behavior Tree nodes during a tick."""

    data: Dict[str, Any] = field(default_factory=dict)

    def get(self, key: str, default: Any = None) -> Any:
        return self.data.get(key, default)

    def set(self, key: str, value: Any) -> None:
        self.data[key] = value


class BTNode:
    """Base interface for all Behavior Tree control, condition, and action nodes."""

    def __init__(self, name: str) -> None:
        self.name = name

    def tick(self, blackboard: Blackboard) -> NodeStatus:
        """Execute one synchronous tick of this node."""
        raise NotImplementedError


class Condition(BTNode):
    """Leaf node evaluating a predicate against the blackboard."""

    def __init__(self, name: str, predicate: Callable[[Blackboard], bool]) -> None:
        super().__init__(name)
        self._predicate = predicate

    def tick(self, blackboard: Blackboard) -> NodeStatus:
        return NodeStatus.SUCCESS if self._predicate(blackboard) else NodeStatus.FAILURE


class Action(BTNode):
    """Leaf node executing an action callback that returns a NodeStatus."""

    def __init__(self, name: str, handler: Callable[[Blackboard], NodeStatus]) -> None:
        super().__init__(name)
        self._handler = handler

    def tick(self, blackboard: Blackboard) -> NodeStatus:
        return self._handler(blackboard)


class Sequence(BTNode):
    """Reactive sequence: ticks children in order; aborts on FAILURE or RUNNING."""

    def __init__(self, name: str, children: List[BTNode]) -> None:
        super().__init__(name)
        self.children = list(children)

    def tick(self, blackboard: Blackboard) -> NodeStatus:
        for child in self.children:
            status = child.tick(blackboard)
            if status != NodeStatus.SUCCESS:
                return status
        return NodeStatus.SUCCESS


class Fallback(BTNode):
    """Reactive selector/fallback: ticks children in priority order until non-FAILURE."""

    def __init__(self, name: str, children: List[BTNode]) -> None:
        super().__init__(name)
        self.children = list(children)

    def tick(self, blackboard: Blackboard) -> NodeStatus:
        for child in self.children:
            status = child.tick(blackboard)
            if status != NodeStatus.FAILURE:
                return status
        return NodeStatus.FAILURE
