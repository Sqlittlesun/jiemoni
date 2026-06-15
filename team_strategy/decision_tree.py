"""轻量级零依赖决策树引擎。

这里提供 Condition/Action 节点和 evaluate() 入口，
用于每 tick 从根节点重新计算策略分支，避免引入额外依赖。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Protocol


class Node(Protocol):
    def tick(self, ctx: Any) -> Any:
        ...


@dataclass
class Condition:
    predicate: Callable[[Any], bool]
    true_child: Node
    false_child: Node

    def tick(self, ctx: Any) -> Any:
        child = self.true_child if self.predicate(ctx) else self.false_child
        return child.tick(ctx)


@dataclass
class Action:
    fn: Callable[[Any], Any]

    def tick(self, ctx: Any) -> Any:
        return self.fn(ctx)


def evaluate(root: Node, ctx: Any) -> Any:
    return root.tick(ctx)


if __name__ == "__main__":
    ctx = {"has_ball": True, "role": "STRIKER"}
    tree = Condition(
        predicate=lambda c: c["has_ball"],
        true_child=Action(lambda c: f"attack:{c['role']}"),
        false_child=Action(lambda c: "search"),
    )
    assert evaluate(tree, ctx) == "attack:STRIKER"
    ctx["has_ball"] = False
    assert evaluate(tree, ctx) == "search"
    print("decision_tree self-test ok")
