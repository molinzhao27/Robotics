"""Compose a movement only from closed, audited legs. Contact nodes are leaves."""
import heapq
import itertools
from .common import require, route

PLAIN = ("neutral","open","personal","rest","hero","spread","fist","round_ok")
PINCHES = tuple("pinch_"+x for x in ("index","middle","ring","little"))
REST = ("open","personal","rest")
PRESENTATION = {"flat":"neutral","splay":"spread","pinch":"pinch_index"}
MASKED = frozenset(("round_ok", *PINCHES))


def logical(n):
    return n.removesuffix("+fan")


def normalize(n, fan):
    require(isinstance(n,str) and n and n == n.strip(), "missing or malformed pose")
    if n.startswith("contact_"):
        n="pinch_"+n[8:]
    n = PRESENTATION.get(n,n)
    require(fan in ("slim","personal"),"invalid fan")
    if fan=="personal" and n not in ("personal","round_ok","hero","neutral","spread") and not n.endswith("+fan"):
        n+="+fan"
    return "personal" if n=="personal+fan" else n


def expected_pad(name):
    n=logical(name)
    if n=="round_ok":
        return "index"
    return n[6:] if n in PINCHES else None


def targets(q):
    return sorted(n for n in q if logical(n) in PLAIN+PINCHES)


def cost(q, name1, name2):
    return max(abs(q[name1][j]-q[name2][j]) for j in q[name1])


def shortest(q, edges, a, b, fan):
    """No wrist or contact-destination shortcuts. Ignore all unproved edges."""
    require(a in targets(q) and b in targets(q) and a!=b, "unknown or identical endpoints")
    suffix = fan=="personal"
    adj = {}
    for key in edges:
        i,j=key.split(">")
        if any(n.endswith("+fan")!=suffix and n not in (a,b,"personal") for n in (i,j)):
            continue
        adj.setdefault(i,set()).add(j)
        adj.setdefault(j,set()).add(i)
    queue=[(0.,(a,))]
    seen=set()
    while queue:
        length,names=heapq.heappop(queue)
        n=names[-1]
        if n==b:
            return names
        if n in seen:
            continue
        seen.add(n)
        for other in sorted(adj.get(n,())):
            if other in seen or (other!=b and expected_pad(other)):
                continue
            span=cost(q,n,other)
            require(span>0., "duplicate edge")
            heapq.heappush(queue,(length+span+4.,(*names,other)))
    raise KeyError("No checked route between "+a+" and "+b)


def assemble(q, edges, names, fan):
    seq = [q[n] for n in names]
    stages = []
    for i,(a,b) in enumerate(zip(names,names[1:])):
        key = a+">"+b
        rev = key not in edges
        if rev:
            key=b+">"+a
        e=edges[key]
        pad = (expected_pad(a) if i == 0 else None) or (expected_pad(b) if i==len(names)-2 else None)
        require(pad==e["pad"],"wrong pad scope")
        stages.append(dict(edge=key, reverse=rev, pad=pad, evidence=e["identifier"]))
    return dict(**route(seq), fan=fan, nodes=list(names), legs=stages)


def published():
    # Route families backed by the standard viewer, plus separate display moves.
    pairs = list(itertools.product(REST, (*PINCHES,"fist")))
    pairs += list(zip(PINCHES,PINCHES[1:]))
    pairs += [("pinch_index","fist"),("pinch_middle","fist"),("open","rest")]
    for a,b in pairs:
        for fan in ("slim","personal"):
            yield a,b,fan,True
    for a,b in (("open","hero"),("rest","hero")):
        yield a,b,"slim",True
    for a,b in (("neutral","open"),("open","personal"),("neutral","round_ok"),
                ("open","round_ok"),("personal","round_ok"),("rest","round_ok"),
                ("open","spread"),("neutral","fist"),("neutral","rest"),
                ("neutral","personal"),("neutral","spread"),("neutral","hero")):
        yield a,b,"slim",False


def publish(q, edges):
    known, refused = {}, {}
    for a,b,fan,standard in published():
        x,y=normalize(a,fan),normalize(b,fan)
        suffix = "+fan" if fan=="personal" else ""
        key = a+suffix+">"+b+suffix
        try:
            if x not in q or y not in q:
                raise KeyError("pending endpoint")
            nodes=shortest(q,edges,x,y,fan)
            known[key] = dict(**assemble(q,edges,nodes,fan), standard=standard)
        except KeyError as exc:
            refused[key] = str(exc)
    return known,refused
