#version 430 core

in vec2 v_quad_uv;
in vec4 v_color;
flat in int v_flags;

out vec4 frag_color;

const int SelectedMask = 1 << 3;

void main()
{
    float distanceFromCenter =
        length(v_quad_uv);

    /*
        Discard outside the quad's inscribed circle.
    */
    if (distanceFromCenter > 1.0)
    {
        discard;
    }

    /*
        Thin ring.
        Decrease this for thinner circles.
    */
    float ringThickness = 0.08;

    float edgeDistance =
        abs(distanceFromCenter - 1.0);

    if (edgeDistance > ringThickness)
    {
        discard;
    }

    vec3 color = v_color.rgb;

    if ((v_flags & SelectedMask) != 0)
    {
        color = mix(
            color,
            vec3(1.0, 1.0, 0.2),
            0.75
        );
    }

    frag_color = vec4(color, 1.0);
}