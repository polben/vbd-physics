#pragma once

#include "scalars_math.h"
#include "color_utils.h"

class LineData{
public:
    LineData(float3 a, float3 b){
        this->a = a;
        this->b = b;
        color = Colors::White;
    }

    LineData(float3 a, float3 b, float3 color){
        this->a = a;
        this->b = b;
        this->color = color;
    }

    float3 a;
    float3 b;
    float3 color;
};

class TriangleData{
public:
    TriangleData(float3 a, float3 b, float3 c, float3 color = Colors::RGB){
        this->v1 = a;
        this->v2 = b;
        this->v3 = c;
        this->color = color;
    }

    float3 v1;
    float3 v2;
    float3 v3;
    float3 color;
};

class CircleData{


public:
    CircleData(float3 position, float radius){
        this->position = position;
        this->radius = radius;
        this->color = Colors::White;
        this->thickness = radius / 10.0f;
    }

    CircleData(float3 position, float radius, float3 color){
        this->position = position;
        this->radius = radius;
        this->color = color;
        this->thickness = radius / 10.0f;
    }

    CircleData(float3 position, float radius, float3 color, float thickness){
        this->position = position;
        this->radius = radius;
        this->color = color;
        this->thickness = thickness;
    }

        float3 position;
    float radius;
    float thickness;
    float3 color;
};

class DotData{
private:
    CircleData circle;


public:
    float3 position;

    DotData(float3 positon, float size) : 
        circle(positon, size * 2, Colors::White, size * 2)
    {
        this->position = positon;
    }

    DotData(float3 positon) : 
        circle(positon, 0.01f, Colors::White, 0.01f)
    {
        this->position = positon;

    }

    DotData(float3 positon, float3 color) : 
        circle(positon, 0.01f, color, 0.01f)
    {
        this->position = positon;

    }

    DotData(float3 positon, float size, float3 color) : 
        circle(positon, size * 2, color, size * 2)
    {
        this->position = positon;

    }


};

