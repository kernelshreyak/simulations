import numpy as np

def perspective(fovy, aspect, near=.05, far=200.):
    f=1/np.tan(fovy/2); m=np.zeros((4,4),'f4');m[0,0]=f/aspect;m[1,1]=f;m[2,2]=(far+near)/(near-far);m[2,3]=2*far*near/(near-far);m[3,2]=-1;return m
def look_at(eye,target,up=np.array([0,0,1],dtype='f4')):
    z=eye-target;z/=np.linalg.norm(z);x=np.cross(up,z);x/=np.linalg.norm(x);y=np.cross(z,x);m=np.eye(4,dtype='f4');m[:3,:3]=np.array([x,y,z]);m[:3,3]=-m[:3,:3]@eye;return m
class Camera:
    def __init__(self): self.yaw=.7;self.pitch=.85;self.distance=52.;self.target=np.array([0.,0.,0.],dtype='f4');self.top=False
    def matrix(self, aspect):
        if self.top: eye=self.target+np.array([0,0,70.],dtype='f4'); return perspective(.78,aspect)@look_at(eye,self.target)
        d=self.distance; eye=self.target+np.array([d*np.cos(self.yaw)*np.cos(self.pitch),d*np.sin(self.yaw)*np.cos(self.pitch),d*np.sin(self.pitch)],'f4')
        return perspective(.82,aspect)@look_at(eye,self.target)
