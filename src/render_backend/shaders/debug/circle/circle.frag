#version 430 core

in vec2 v_quad_uv;
in vec4 v_color;

out vec4 frag_color;

void main()
{
    float distanceFromCenter = length(v_quad_uv);

    if (distanceFromCenter > 1.0)
    {
        discard;
    }

    float ringThickness = 0.01;

    /*
        One screen pixel expressed in the circle's UV space.
        This grows automatically when the circle is small.
    */
    // magic
    float pixelWidth = fwidth(distanceFromCenter);

    /*
        Preserve the requested thickness, but never let the ring
        become thinner than roughly one screen pixel.
    */
    float visibleThickness = max(ringThickness, pixelWidth);

    float edgeDistance = abs(distanceFromCenter - 1.0);

    if (edgeDistance > visibleThickness)
    {
        discard;
    }

    frag_color = vec4(v_color.rgb, 1.0);
}