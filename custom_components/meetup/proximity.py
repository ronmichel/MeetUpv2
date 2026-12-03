"""Proximity shortcut and effective stationary anchor; SI units only."""
from dataclasses import dataclass
from itertools import combinations
from .tile_grid import distance

@dataclass(frozen=True)
class Position:
    point:tuple
    mode:str
    walking_mps:float
    accuracy:float|None
    zone:bool=False

    @property
    def stationary(self):return self.zone or self.mode=='stationary'
    @property
    def accurate(self):return self.zone or self.accuracy is not None and 0<=self.accuracy<35


def classify(positions,previous_together=False):
    if not 2<=len(positions)<=4:raise ValueError('2–4 sources required')
    stationary=tuple(i for i,p in enumerate(positions) if p.stationary)
    mobile=tuple(i for i in range(len(positions)) if i not in stationary)
    if len(stationary)>1 and (not all(positions[i].accurate for i in stationary) or any(distance(positions[i].point,positions[j].point)>10 for i,j in combinations(stationary,2))):
        return 'stationary_conflict',mobile,None
    anchor=min(stationary,key=lambda i:(not positions[i].zone,positions[i].point,i)) if stationary else None
    if all(p.accurate for p in positions) and all(distance(a.point,b.point)<=(15 if previous_together else 10) for a,b in combinations(positions,2)):
        return 'co_located',mobile,anchor
    if not mobile:return 'stationary_conflict',mobile,anchor
    return 'routing',mobile,anchor


def nearby_groups(positions,flags,previous=()):
    """Complete-link proximity groups; no chaining or mixed routing modes."""
    labels=[None]*len(positions)
    if len(positions)<3:return tuple(labels)
    previous=previous if len(previous)==len(positions) else labels
    def compatible(i,j):
        a,b=positions[i],positions[j]
        limit=15 if previous[i] is not None and previous[i]==previous[j] else 10
        return not a.stationary and not b.stationary and a.accurate and b.accurate and a.mode==b.mode and a.walking_mps==b.walking_mps and flags[i]==flags[j] and distance(a.point,b.point)<=limit
    for i in range(len(positions)):
        if labels[i] is not None:continue
        group=[i]
        for j in range(i+1,len(positions)):
            if labels[j] is None and all(compatible(k,j) for k in group):group.append(j)
        if len(group)>1:
            for j in group:labels[j]=i
    return tuple(labels)
