#version 330 core 

out vec4 FragColor;
in vec3 FragPos;

uniform float time;

void main() {
    float dist = length(FragPos);
    float normalizedDist = dist / 10.0;
    vec3 nearColor = vec3(1.0, 1.0, 1.0);
    vec3 farColor = vec3(1.0, 1.0, 1.0);
    vec3 color = mix(nearColor, farColor, normalizedDist);
    float pulse = sin(time * 2.0 - dist * 0.5) * 0.5 + 0.5;
    color *= (0.7 + pulse * 0.3);
    vec3 dx = dFdx(FragPos);
    vec3 dy = dFdy(FragPos);
    vec3 Normal = normalize(cross(dx, dy));
    vec3 viewDir = normalize(-FragPos);
    float fresnel = pow(1.0 - abs(dot(viewDir, Normal)), 3.0);
    color += fresnel * normalizedDist * vec3(0.2, 0.2, 0.2);
    FragColor = vec4(color, 1.0);
}
