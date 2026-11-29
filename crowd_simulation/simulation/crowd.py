"""GPU-resident structure-of-arrays crowd simulation."""
from time import perf_counter
import numpy as np
import os
from pathlib import Path
from .spatial_grid import SpatialGrid

CUDA = r'''
extern "C" __global__
void crowd_step(float* x,float* y,float* vx,float* vy,const float* gx,const float* gy,
 const float* rad,const float* desired,const int* active,const int* cellx,const int* celly,
 const int* order,const int* starts,const int* ends,int* next_active,int* neigh,
 const float* obs,int n,int width,int cells,int nobs,float half,float cell,float dt,
 float relax,float repel,float repel_range,float contact,float wall,float wall_range,
 float maxspeed,float maxacc,int maxcell,int evacuation) {
 int i=blockIdx.x*blockDim.x+threadIdx.x; if(i>=n || !active[i]) return;
 float px=x[i],py=y[i], ax=0,ay=0; float dx=gx[i]-px,dy=gy[i]-py;
 float dl=sqrtf(dx*dx+dy*dy)+1e-6f; ax+=(desired[i]*dx/dl-vx[i])/relax; ay+=(desired[i]*dy/dl-vy[i])/relax;
 int count=0;
 for(int oy=-1;oy<=1;oy++) for(int ox=-1;ox<=1;ox++) { int cx=cellx[i]+ox,cy=celly[i]+oy; if(cx<0||cy<0||cx>=width||cy>=width) continue; int c=cx+cy*width; int e=min(ends[c],starts[c]+maxcell);
  for(int p=starts[c];p<e;p++){int j=order[p]; if(j==i || !active[j])continue; float qx=px-x[j],qy=py-y[j]; float d2=qx*qx+qy*qy; if(d2>1e-8f && d2<cell*cell*2.01f){float d=sqrtf(d2), nx=qx/d,ny=qy/d; float overlap=rad[i]+rad[j]-d; float f=repel*expf((rad[i]+rad[j]-d)/repel_range); if(overlap>0)f+=contact*overlap; ax+=f*nx;ay+=f*ny;count++;}}
 }
 // rectangular walls. Exit remains open at east wall during evacuation.
 float l=px+half-rad[i], r=half-px-rad[i], b=py+half-rad[i], t=half-py-rad[i];
 if(l<wall_range) ax+=wall*expf(-fmaxf(l,0.f)/wall_range); if(b<wall_range) ay+=wall*expf(-fmaxf(b,0.f)/wall_range);
 if(t<wall_range) ay-=wall*expf(-fmaxf(t,0.f)/wall_range); if(!evacuation || fabsf(py)>3.f) if(r<wall_range) ax-=wall*expf(-fmaxf(r,0.f)/wall_range);
 for(int q=0;q<nobs;q++){float qx=px-obs[q*3],qy=py-obs[q*3],d=sqrtf(qx*qx+qy*qy)+1e-6f, gap=d-rad[i]-obs[q*3+2]; if(gap<wall_range){float f=wall*expf(-fmaxf(gap,0.f)/wall_range);ax+=f*qx/d;ay+=f*qy/d; if(gap<0){ax+=contact*(-gap)*qx/d;ay+=contact*(-gap)*qy/d;}}}
 float al=sqrtf(ax*ax+ay*ay); if(al>maxacc){ax*=maxacc/al;ay*=maxacc/al;} float nvx=vx[i]+ax*dt,nvy=vy[i]+ay*dt; float sp=sqrtf(nvx*nvx+nvy*nvy);if(sp>maxspeed){nvx*=maxspeed/sp;nvy*=maxspeed/sp;} px+=nvx*dt;py+=nvy*dt;
 x[i]=px;y[i]=py;vx[i]=nvx;vy[i]=nvy; neigh[i]=count; next_active[i]=(evacuation && px>half+.5f && fabsf(py)<3.f)?0:1;
}'''

class Crowd:
    def __init__(self, cfg, initial, use_gpu=True, scenario='evacuation'):
        self.cfg, self.scenario = cfg, scenario
        try:
            # CuPy's [ctk] wheel supplies headers on driver-only Linux hosts. Point
            # CuPy at that runtime before importing it; a system CUDA_PATH wins.
            if 'CUDA_PATH' not in os.environ:
                import nvidia.cuda_runtime
                os.environ['CUDA_PATH'] = str(Path(next(iter(nvidia.cuda_runtime.__path__))))
            import cupy as cp
            self.cp = cp if use_gpu else None
        except ImportError: self.cp = None
        if self.cp is None:
            raise RuntimeError('CuPy is required for real-time simulation. Install requirements with Python 3.11/3.12.')
        cp=self.cp; self.n=len(initial['x']); self.grid=SpatialGrid(cp,cfg.room_half_extent,cfg.grid_cell_size)
        for key in ('x','y','gx','gy','radius','speed','group'):
            setattr(self,key,cp.asarray(initial[key]))
        self.vx=cp.zeros(self.n,cp.float32);self.vy=cp.zeros(self.n,cp.float32);self.active=cp.ones(self.n,cp.int32)
        self.next_active=cp.ones(self.n,cp.int32); self.neighbors=cp.zeros(self.n,cp.int32)
        obs=initial['obstacles']; self.obstacles=cp.asarray(obs.ravel() if len(obs) else np.zeros(3,np.float32))
        self.nobs=len(obs); self.kernel=cp.RawKernel(CUDA,'crowd_step'); self.timings={}

    def step(self):
        cp,cfg=self.cp,self.cfg; t=perf_counter(); cx,cy=self.grid.build(self.x,self.y,self.active); self.timings['grid_ms']=(perf_counter()-t)*1000
        t=perf_counter(); bs=256
        self.kernel(((self.n+bs-1)//bs,), (bs,), (self.x,self.y,self.vx,self.vy,self.gx,self.gy,self.radius,self.speed,self.active,cx,cy,self.grid.order,self.grid.starts,self.grid.ends,self.next_active,self.neighbors,self.obstacles,np.int32(self.n),np.int32(self.grid.width),np.int32(self.grid.cells),np.int32(self.nobs),np.float32(cfg.room_half_extent),np.float32(cfg.grid_cell_size),np.float32(cfg.dt),np.float32(cfg.relaxation_time),np.float32(cfg.repulsion_strength),np.float32(cfg.repulsion_range),np.float32(cfg.contact_stiffness),np.float32(cfg.wall_strength),np.float32(cfg.wall_range),np.float32(cfg.maximum_speed),np.float32(cfg.maximum_acceleration),np.int32(cfg.max_neighbors_per_cell),np.int32(self.scenario=='evacuation')))
        self.active,self.next_active=self.next_active,self.active; self.timings['forces_integration_ms']=(perf_counter()-t)*1000

    def instance_data(self):
        """The sole deliberate device-to-host boundary in the robust renderer fallback."""
        cp=self.cp; heading=cp.arctan2(self.vy,self.vx)
        color=cp.where(self.group==0,cp.float32(0.0),cp.float32(1.0))
        return cp.asnumpy(cp.stack((self.x,self.y,self.radius,heading,color,self.active),axis=1))

    def stats(self):
        cp=self.cp; mask=self.active.astype(bool); count=max(1,int(cp.count_nonzero(mask).get()))
        speed=cp.sqrt(self.vx*self.vx+self.vy*self.vy)
        return {'active':count,'evacuated':self.n-count,'average_speed':float(cp.sum(speed*mask).get()/count),
                'max_speed':float(cp.max(speed).get()),'average_neighbors':float(cp.sum(self.neighbors*mask).get()/count)}
