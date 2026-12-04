"""Routing only consumes integer ride states through this interface."""
from .tile_grid import interpolate


class CarTaxiAdapter:
    def __init__(self,overlay,cost_view=None):self.overlay=overlay;self.view=cost_view
    def depart(self,node,strict=False):
        for a in self.overlay.car_out(node):
            if strict or self.overlay.stop(a):yield a
    def cost(self,a):return self.overlay.arc_cost(a,self.view)
    def leg(self,a,fraction=1.):
        orig,u,v,l,r,_,_=self.overlay.arc(a);p=self.overlay.point('car',u);q=self.overlay.point('car',v)
        return ('car',p,interpolate(p,q,fraction),self.overlay.network.car.arc_len[orig]*abs(r-l)*fraction,orig)
    def coord_of(self,state):return self.overlay.point('car',self.overlay.arc(state)[2])
