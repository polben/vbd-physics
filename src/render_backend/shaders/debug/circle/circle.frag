#version 430 core

in vec2 v_quad_uv;
in vec4 v_color;

out vec4 frag_color;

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

    frag_color = vec4(v_color.rgb, 1.0);
}