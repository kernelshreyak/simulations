#version 330
in vec3 normal; in vec3 color; out vec4 fragColor;
void main(){float l=.32+.68*max(0.,dot(normalize(normal),normalize(vec3(.3,.4,.85))));fragColor=vec4(color*l,1);}
