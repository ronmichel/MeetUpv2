"""Conservative guard for real, paid off-network walking connectors."""
from .csr_graph import SpatialIndex
from .tile_grid import cross,dot,vector,coord,distance,interpolate,unit


def intersects(a,b,c,d):
    """Minor great-circle segments. Collinear contact is conservatively blocked."""
    av,bv,cv,dv=map(vector,(a,b,c,d))
    n,m=cross(av,bv),cross(cv,dv);v=cross(n,m)
    def contains(p,x,y):
        return distance(x,p)+distance(p,y)<=distance(x,y)+1e-4
    if dot(v,v)<1e-32:
        return any(contains(p,x,y) for p,x,y in ((a,c,d),(b,c,d),(c,a,b),(d,a,b)))
    v=unit(v)
    for w in (v,tuple(-x for x in v)):
        p=coord(w)
        if contains(p,a,b) and contains(p,c,d):return True
    return False


class _ObstacleGraph:
    def __init__(self,segments,previous=None):
        self.segments=segments;lengths=previous.edge_len if previous is not None else ()
        self.edge_len=lengths+tuple(distance(a,b) for a,b in segments[len(lengths):])
    def endpoints(self,e):return 2*e,2*e+1
    def point(self,n):return self.segments[n//2][n%2]


class ConnectorGuard:
    def __init__(self,network,previous=None):
        self.segments=network.obstacles;self.index=None;self._previous=previous.index if previous is not None else None
    def permits(self,a,b):
        if not self.segments:return True
        length=distance(a,b)
        if length<=1e-7:return True
        if self.index is None:
            self.index=SpatialIndex(_ObstacleGraph(self.segments,self._previous.graph if self._previous else None),self._previous);self._previous=None
        mid=interpolate(a,b,.5)
        return not any(intersects(a,b,*self.segments[e]) for e in self.index.candidates(mid,length/2+1e-4))
