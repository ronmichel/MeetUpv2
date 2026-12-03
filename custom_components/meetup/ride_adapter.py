"""Routing only consumes integer ride states through this interface."""
from typing import Protocol,Iterable
from math import isfinite
from .tile_grid import CAR_CAP


class RideAdapter(Protocol):
    speed_cap_mps:float
    def board_from_walk(self,node:int,t:float)->Iterable[tuple[int,float,object]]:...
    def expand(self,state:int,t:float)->Iterable[tuple[int,float,object]]:...
    def alight_to_walk(self,state:int)->tuple[int,object]|None:...
    def coord_of(self,state:int)->tuple[float,float]:...


class CarTaxiAdapter:
    speed_cap_mps=CAR_CAP
    def __init__(self,overlay,cost_view=None):self.overlay=overlay;self.view=cost_view
    def depart(self,node,strict=False):
        for a in self.overlay.car_out(node):
            if strict or self.overlay.stop(a):yield a
    def cost(self,a):return self.overlay.arc_cost(a,self.view)
    def leg(self,a,fraction=1.):
        from .tile_grid import interpolate
        orig,u,v,l,r,_,_=self.overlay.arc(a);p=self.overlay.point('car',u);q=self.overlay.point('car',v)
        return ('car',p,interpolate(p,q,fraction),self.overlay.network.car.arc_len[orig]*abs(r-l)*fraction,orig)
    def board_from_walk(self,node,t):
        c=self.overlay.other('walk',node)
        if c<0:return
        for a in self.depart(c):
            d=self.cost(a)
            if isfinite(d):yield a,t+d,self.leg(a)
    def expand(self,state,t):
        for a in self.overlay.turns(state):
            d=self.cost(a)
            if isfinite(d):yield a,t+d,self.leg(a)
    def alight_to_walk(self,state):
        if not self.overlay.stop(state):return None
        w=self.overlay.other('car',self.overlay.arc(state)[2])
        return (w,None) if w>=0 else None
    def coord_of(self,state):return self.overlay.point('car',self.overlay.arc(state)[2])
