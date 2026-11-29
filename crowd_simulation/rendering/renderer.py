from pathlib import Path
import numpy as np
import moderngl
from .meshes import cylinder, box_lines, ground, obstacle_lines, exit_line
from .camera import Camera

class Renderer:
    """ModernGL renderer: exactly one instanced draw call renders every agent."""
    def __init__(self, window, cfg, n, obstacles=()):
        self.ctx=moderngl.create_context();self.ctx.enable(moderngl.DEPTH_TEST);self.window=window;self.cfg=cfg;self.camera=Camera(); root=Path(__file__).parent/'shaders'
        self.agent_prog=self.ctx.program(vertex_shader=(root/'agent.vert').read_text(),fragment_shader=(root/'agent.frag').read_text())
        self.env_prog=self.ctx.program(vertex_shader=(root/'environment.vert').read_text(),fragment_shader=(root/'environment.frag').read_text())
        verts,inds=cylinder(); self.base=self.ctx.buffer(verts.tobytes());self.index=self.ctx.buffer(inds.tobytes())
        line=box_lines(cfg.room_half_extent);self.room=self.ctx.buffer(line.tobytes());self.roomvao=self.ctx.simple_vertex_array(self.env_prog,self.room,'in_pos')
        floor=ground(cfg.room_half_extent);self.floor=self.ctx.buffer(floor.tobytes());self.floorvao=self.ctx.simple_vertex_array(self.env_prog,self.floor,'in_pos')
        ex=exit_line(cfg.room_half_extent);self.exit=self.ctx.buffer(ex.tobytes());self.exitvao=self.ctx.simple_vertex_array(self.env_prog,self.exit,'in_pos')
        self.instances=self.vao=self.obs=self.obsvao=None
        self.reset_scene(n, obstacles)

    def reset_scene(self, n, obstacles=()):
        for resource in (self.vao, self.instances, self.obsvao, self.obs):
            if resource is not None: resource.release()
        self.instances=self.ctx.buffer(reserve=n*6*4,dynamic=True)
        self.vao=self.ctx.vertex_array(self.agent_prog,[(self.base,'3f 3f','in_pos','in_normal'),(self.instances,'2f 1f 1f 1f 1f/i','i_pos','i_radius','i_heading','i_group','i_active')],self.index)
        obs=obstacle_lines(obstacles);self.obs=self.obsvao=None
        if len(obs): self.obs=self.ctx.buffer(obs.tobytes());self.obsvao=self.ctx.simple_vertex_array(self.env_prog,self.obs,'in_pos')
    def render(self, data):
        import glfw
        self.ctx.enable_only(moderngl.DEPTH_TEST)
        w,h=glfw.get_framebuffer_size(self.window);self.ctx.viewport=(0,0,w,h);self.ctx.clear(.035,.045,.065,1);self.instances.write(data.astype('f4',copy=False).tobytes())
        mvp=self.camera.matrix(w/max(h,1));self.agent_prog['mvp'].write(mvp.T.tobytes());self.vao.render(instances=len(data))
        self.env_prog['mvp'].write(mvp.T.tobytes());self.env_prog['color'].value=(.08,.11,.14);self.floorvao.render(mode=moderngl.TRIANGLE_STRIP)
        self.env_prog['color'].value=(.65,.68,.72);self.roomvao.render(mode=moderngl.LINE_STRIP)
        self.env_prog['color'].value=(.2,.95,.35);self.exitvao.render(mode=moderngl.LINES)
        if self.obsvao: self.env_prog['color'].value=(.95,.78,.2);self.obsvao.render(mode=moderngl.LINE_STRIP)
