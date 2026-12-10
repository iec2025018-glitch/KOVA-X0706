"""bt_lite: a minimal behaviour-tree executor (py_trees is not installed on this machine; no installs allowed).

Status: SUCCESS, FAILURE, RUNNING. Every node has tick() -> status, reset() (called when a running node is
pre-empted or its parent restarts), a name, and a blackboard (shared dict).

Composites
  Sequence(children, memory=True)    ticks children in order; with memory a RUNNING child is resumed next tick
  Fallback(children, memory=True)    first child that does not fail wins (a.k.a. Selector)
  ReactiveSequence / ReactiveFallback  memory=False: conditions are re-checked from the first child every tick and a
                                     running child that loses priority is reset (pre-empted)
Decorators
  Inverter, ForceSuccess, Retry(n), Timeout(seconds, clock)
Leaves
  Condition(fn) -> SUCCESS if fn(bb) else FAILURE
  Action        subclass: on_start(), update() -> status, on_stop(); the executor calls on_start on the first tick
                after a reset
Tree.tick() ticks the root and returns the status; Tree.trace() returns the names of the nodes ticked in the last
tick that were RUNNING or SUCCESS (for logging which branch is active).
"""
SUCCESS, FAILURE, RUNNING = 'SUCCESS', 'FAILURE', 'RUNNING'


class Node:
    def __init__(self, name):
        self.name = name
        self.status = None
        self.bb = None
        self.tree = None

    def bind(self, bb, tree):
        self.bb, self.tree = bb, tree
        for c in self.kids():
            c.bind(bb, tree)

    def kids(self):
        return []

    def tick(self):
        s = self._tick()
        self.status = s
        if self.tree is not None and s in (RUNNING, SUCCESS):
            self.tree._trace.append((self.name, s))
        return s

    def _tick(self):
        raise NotImplementedError

    def reset(self):
        if self.status == RUNNING:
            self._halt()
        self.status = None
        for c in self.kids():
            c.reset()

    def _halt(self):
        pass


class Composite(Node):
    def __init__(self, name, children, memory=True):
        super().__init__(name)
        self.children = list(children)
        self.memory = memory
        self.idx = 0

    def kids(self):
        return self.children

    def reset(self):
        super().reset()
        self.idx = 0


class Sequence(Composite):
    def _tick(self):
        start = self.idx if self.memory else 0
        for i in range(start, len(self.children)):
            c = self.children[i]
            s = c.tick()
            if s == RUNNING:
                for o in self.children[i + 1:]:
                    o.reset()                     # a lower-priority branch that was running is pre-empted
                self.idx = i
                return RUNNING
            if s == FAILURE:
                for o in self.children[i + 1:]:
                    o.reset()
                self.idx = 0
                return FAILURE
        self.idx = 0
        return SUCCESS


class Fallback(Composite):
    def _tick(self):
        start = self.idx if self.memory else 0
        for i in range(start, len(self.children)):
            c = self.children[i]
            s = c.tick()
            if s in (RUNNING, SUCCESS):
                for o in self.children[i + 1:]:
                    o.reset()
                self.idx = i if s == RUNNING else 0
                return s
        self.idx = 0
        return FAILURE


def ReactiveSequence(name, children):
    return Sequence(name, children, memory=False)


def ReactiveFallback(name, children):
    return Fallback(name, children, memory=False)


class Decorator(Node):
    def __init__(self, name, child):
        super().__init__(name)
        self.child = child

    def kids(self):
        return [self.child]


class Inverter(Decorator):
    def _tick(self):
        s = self.child.tick()
        return {SUCCESS: FAILURE, FAILURE: SUCCESS}.get(s, s)


class ForceSuccess(Decorator):
    def _tick(self):
        s = self.child.tick()
        return RUNNING if s == RUNNING else SUCCESS


class Retry(Decorator):
    def __init__(self, name, child, n):
        super().__init__(name, child)
        self.n, self.k = n, 0

    def _tick(self):
        s = self.child.tick()
        if s == FAILURE:
            self.k += 1
            if self.k < self.n:
                self.child.reset()
                return RUNNING
            self.k = 0
            return FAILURE
        if s == SUCCESS:
            self.k = 0
        return s

    def reset(self):
        super().reset()
        self.k = 0


class Timeout(Decorator):
    def __init__(self, name, child, seconds, clock):
        super().__init__(name, child)
        self.sec, self.clock, self.t0 = seconds, clock, None

    def _tick(self):
        if self.t0 is None:
            self.t0 = self.clock()
        if self.clock() - self.t0 > self.sec:
            self.child.reset()
            self.t0 = None
            return FAILURE
        s = self.child.tick()
        if s != RUNNING:
            self.t0 = None
        return s

    def reset(self):
        super().reset()
        self.t0 = None


class Condition(Node):
    def __init__(self, name, fn):
        super().__init__(name)
        self.fn = fn

    def _tick(self):
        return SUCCESS if self.fn(self.bb) else FAILURE


class Action(Node):
    def __init__(self, name):
        super().__init__(name)
        self.started = False

    def _tick(self):
        if not self.started:
            self.started = True
            self.on_start()
        s = self.update()
        if s != RUNNING:
            self.on_stop(s)
            self.started = False
        return s

    def reset(self):
        if self.started:
            self.on_stop(None)
            self.started = False
        super().reset()

    def on_start(self):
        pass

    def update(self):
        return SUCCESS

    def on_stop(self, status):
        pass


class Tree:
    def __init__(self, root, bb=None):
        self.root = root
        self.bb = bb if bb is not None else {}
        self._trace = []
        root.bind(self.bb, self)

    def tick(self):
        self._trace = []
        return self.root.tick()

    def trace(self):
        return [n for n, s in self._trace]
