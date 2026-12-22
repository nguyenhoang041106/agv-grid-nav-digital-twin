# sensing.py -- what the robot BELIEVES about blocked nodes (desktop only).
#
# grid_nav.navigate trusts one sonar check forever. These models decide how many
# checks to take and how long to keep believing them:
#
#   Belief     one check decides, optional expiry (grid_nav behaviour when expiry is None)
#   NofM       N hits out of M checks -> blocked; majority of clears -> free
#   LogOdds    Bayesian occupancy per node: every check adds log-odds evidence from
#              the sonar's miss / false-positive rates; checks repeat until the
#              probability is clearly high or low; evidence fades with a half-life
#
# One "check" = one blocked_ahead() call (itself the median of SONAR_SAMPLES pings).
# Interface used by navigate_plus:
#   begin(node)              a new decision about this node starts
#   update(node, hit, t)  -> BLOCKED | FREE | AGAIN (check once more)
#   blocked(t)            -> set of nodes believed blocked at time t (applies expiry)
#   forget_all()             drop everything (used when no path is left)

import math

BLOCKED, FREE, AGAIN = "BLOCKED", "FREE", "AGAIN"


def _binom_tail(k, n, p):
    return sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k, n + 1))


def check_probs(noise, pings=3, threshold_cm=27.0, phantom=(5.0, 25.0)):
    """(P(check says blocked | node occupied), P(check says blocked | node free))
    for a median-of-`pings` check, from the per-ping noise in agv_config.Noise."""
    short_occ = 1.0 - noise.sonar_miss                      # a miss is the only way to read long
    lo, hi = phantom
    frac = min(1.0, max(0.0, (threshold_cm - lo) / (hi - lo)))
    short_free = (1.0 - noise.sonar_miss) * noise.sonar_false_pos * frac
    need = pings // 2 + 1
    return _binom_tail(need, pings, short_occ), _binom_tail(need, pings, short_free)


class Belief:
    name = "single"

    def __init__(self, expiry_s=None):
        self.expiry_s = expiry_s
        self.since = {}                 # node -> time it was last seen blocked
        self.checks = 0

    def begin(self, node):
        pass

    def update(self, node, hit, t):
        self.checks += 1
        if hit:
            self.since[node] = t
            return BLOCKED
        self.since.pop(node, None)
        return FREE

    def blocked(self, t=0.0):
        if self.expiry_s is not None:
            for n in [n for n, t0 in self.since.items() if t - t0 >= self.expiry_s]:
                del self.since[n]
        return set(self.since)

    def forget_all(self):
        self.since.clear()


class NofM(Belief):
    def __init__(self, n=2, m=3, expiry_s=None):
        Belief.__init__(self, expiry_s)
        self.n, self.m = n, m
        self.name = "%d-of-%d" % (n, m)
        self.hits = self.clears = 0

    def begin(self, node):
        self.hits = self.clears = 0

    def update(self, node, hit, t):
        self.checks += 1
        if hit:
            self.hits += 1
        else:
            self.clears += 1
        if self.hits >= self.n:
            self.since[node] = t
            return BLOCKED
        if self.clears >= self.m - self.n + 1:
            self.since.pop(node, None)
            return FREE
        return AGAIN


class LogOdds(Belief):
    name = "log-odds"

    def __init__(self, p_hit_occ=0.95, p_hit_free=0.05, prior=0.2, p_block=0.95, p_free=0.05,
                 max_checks=5, half_life_s=None):
        Belief.__init__(self, None)
        eps = 1e-3
        a = min(1 - eps, max(eps, p_hit_occ))
        b = min(1 - eps, max(eps, p_hit_free))
        self.l_hit = math.log(a / b)                        # evidence of one "blocked" answer
        self.l_clear = math.log((1 - a) / (1 - b))          # evidence of one "clear" answer
        lo = lambda p: math.log(p / (1 - p))
        self.l0, self.l_block, self.l_free = lo(prior), lo(p_block), lo(p_free)
        self.max_checks = max_checks
        self.half_life_s = half_life_s
        self.L = {}                     # node -> (log-odds, time of last update)
        self.declared = set()           # nodes declared blocked (kept while p > 0.5: hysteresis)
        self.n = 0

    def _now(self, node, t):
        if node not in self.L:
            return self.l0
        l, t0 = self.L[node]
        if self.half_life_s:            # evidence fades back to the prior
            l = self.l0 + (l - self.l0) * 0.5 ** (max(0.0, t - t0) / self.half_life_s)
        return l

    def probability(self, node, t=0.0):
        return 1.0 / (1.0 + math.exp(-self._now(node, t)))

    def begin(self, node):
        self.n = 0

    def update(self, node, hit, t):
        self.checks += 1
        self.n += 1
        l = self._now(node, t) + (self.l_hit if hit else self.l_clear)
        l = max(-12.0, min(12.0, l))
        self.L[node] = (l, t)
        if l >= self.l_block or (self.n >= self.max_checks and l > 0):
            self.declared.add(node)                         # (2nd case: out of checks, go with the evidence)
            return BLOCKED
        if hit:
            return AGAIN            # never clear a node the sonar is echoing from right now
        if l <= self.l_free or self.n >= self.max_checks:
            self.declared.discard(node)
            return FREE
        return AGAIN

    def blocked(self, t=0.0):
        # a declared node stays blocked until its evidence has faded to 50 %
        self.declared = {n for n in self.declared if self._now(n, t) > 0.0}
        return set(self.declared)

    def forget_all(self):
        self.L.clear()
        self.declared.clear()


def make_belief(name="single", noise=None, pings=3, expiry_s=None, threshold_cm=27.0):
    if name == "single":
        return Belief(expiry_s)
    if name == "nofm":
        return NofM(2, 3, expiry_s)
    if name == "logodds":
        a, b = check_probs(noise, pings, threshold_cm) if noise is not None else (0.95, 0.05)
        return LogOdds(a, b, half_life_s=expiry_s)
    raise ValueError(name)
