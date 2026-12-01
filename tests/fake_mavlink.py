"""Fake pymavlink link (same recv_match()/mav.*_send() surface) for adapter tests — records everything sent."""
from types import SimpleNamespace as NS


class _Msg(NS):
    def get_type(self): return self._t


def msg(t, **kw):
    return _Msg(_t=t, **kw)


class _Mav:
    def __init__(self, sent): self._s = sent
    def __getattr__(self, name):
        if name.endswith('_send'):
            return lambda *a, **k: self._s.append((name[:-5], a))
        raise AttributeError(name)


class FakeLink:
    def __init__(self):
        self.inbox, self.sent = [], []
        self.mav = _Mav(self.sent)

    def push(self, *msgs): self.inbox.extend(msgs)

    def recv_match(self, blocking=False, type=None):
        return self.inbox.pop(0) if self.inbox else None

    def sent_of(self, kind): return [a for k, a in self.sent if k == kind]
