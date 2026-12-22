"""区域恢复调度；纯状态机，不写TF、不降低配准保护。"""
import math

class RecoveryPolicy:
    def __init__(self, graph, budget=45., failures=3, confirmation_grace=30., cooldown=10.):
        if not all(math.isfinite(x) for x in (budget,confirmation_grace,cooldown)) or budget<=confirmation_grace or confirmation_grace<0 or failures<1 or cooldown<0:raise ValueError('invalid recovery limits')
        self.graph={int(k):[int(x) for x in v] for k,v in graph.items()}
        for k,vs in self.graph.items():
            if k not in range(1,14) or len(vs)!=len(set(vs)) or k in vs or any(x not in range(1,14) or k not in self.graph.get(x,[]) for x in vs):raise ValueError('invalid/asymmetric adjacency')
        self.budget=budget;self.required=failures;self.grace=confirmation_grace;self.cooldown=cooldown
        self.reset()
    def reset(self):
        self.last_reliable=0;self.tracking=False;self.initialized=False;self.plan=[];self.index=0;self.started=None;self.failures=0;self.last_confirmation=None;self.retry_at=0.
    def reliable(self, region):
        if self.tracking and int(region) in self.graph:self.last_reliable=int(region)
    def applied(self):
        self.initialized=True;self.tracking=True;self.plan=[];self.started=None;self.failures=0;self.retry_at=0.;self.index=0;self.last_confirmation=None
    def lost(self):
        if not self.initialized:return
        self.tracking=False
        if not self.plan and self.last_reliable:
            self.plan=[self.last_reliable]+self.graph[self.last_reliable];self.index=0;self.started=None
    def armed(self, now):
        self.started=now;self.failures=0;self.last_confirmation=None
    def evidence(self, now, matched=False):
        if self.started is None:return
        if matched:self.last_confirmation=now
        else:self.failures+=1
    def desired(self, now):
        if self.tracking or not self.plan or now<self.retry_at:return None
        if self.started is None:return self.plan[self.index]
        if now-self.started<self.budget or self.failures<self.required:return None
        if self.last_confirmation is not None and now-self.last_confirmation<self.grace:return None
        self.index+=1;self.started=None
        if self.index==len(self.plan):
            self.index=0;self.retry_at=now+self.cooldown;return None
        return self.plan[self.index]
