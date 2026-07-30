#version 430 core

in vec3 v_normal;
in vec3 v_color;

out vec4 frag_color;

void main()
{
    vec3 lightDirection =
        normalize(vec3(0.5, 1.0, 0.25));

    float diffuse =
        max(dot(normalize(v_normal), lightDirection), 0.1);

    frag_color =
        vec4(v_color * diffuse, 1.0);
}