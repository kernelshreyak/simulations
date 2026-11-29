import numpy as np
def cylinder(segments=10):
    v=[]
    for z in (0.,1.):
        for i in range(segments):
            a=2*np.pi*i/segments; v.extend((np.cos(a),np.sin(a),z,np.cos(a),np.sin(a),0.))
    ind=[]
    for i in range(segments):
        j=(i+1)%segments;ind += [i,j,segments+j,i,segments+j,segments+i]
    return np.asarray(v,'f4'),np.asarray(ind,'i4')
def box_lines(half):
    # One continuous 3-D room outline; the east-side line visually leaves an exit gap.
    z=1.8
    return np.asarray([[-half,-half,0],[half,-half,0],[half,-half,z],[half,-half,0],[half,half,0],[half,half,z],[half,half,0],[-half,half,0],[-half,half,z],[-half,half,0],[-half,-half,0]],'f4')
def ground(half):
    return np.asarray([[-half,-half,-.01],[half,-half,-.01],[-half,half,-.01],[half,half,-.01]],'f4')
def obstacle_lines(obstacles, segments=24):
    out=[]
    for ox,oy,r in obstacles:
        for z in (0.,1.5):
            out += [[ox+r*np.cos(2*np.pi*i/segments),oy+r*np.sin(2*np.pi*i/segments),z] for i in range(segments+1)]
    return np.asarray(out,'f4') if out else np.zeros((0,3),'f4')
def exit_line(half):
    return np.asarray([[half+.02,-3.,.02],[half+.02,3.,.02]],'f4')
