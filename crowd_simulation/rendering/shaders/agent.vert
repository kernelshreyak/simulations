#version 330
in vec3 in_pos; in vec3 in_normal; in vec2 i_pos; in float i_radius; in float i_heading; in float i_group; in float i_active;
uniform mat4 mvp; out vec3 normal; out vec3 color;
void main(){float c=cos(i_heading),s=sin(i_heading); vec2 p=vec2(c*in_pos.x-s*in_pos.y,s*in_pos.x+c*in_pos.y)*i_radius+i_pos; gl_Position=mvp*vec4(p,in_pos.z*1.7,1);normal=vec3(c*in_normal.x-s*in_normal.y,s*in_normal.x+c*in_normal.y,in_normal.z);color=mix(vec3(.12,.55,.95),vec3(.98,.35,.12),i_group); if(i_active<.5) gl_Position=vec4(2,2,2,1);}
