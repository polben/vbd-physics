#pragma once



struct dvec3{
    double x;
    double y;
    double z;
    double _padding;

public:
    dvec3(){
        x = 0; y = 0; z = 0;
        pad0();
    }

    dvec3(double val){
        x = val; y = val; z = val;
        pad0();
    }

    dvec3(double x, double y, double z){
        this->x = x;
        this->y = y;
        this->z = z;
        pad0();
    }

// operators
public:
    dvec3 operator-() const;

    dvec3 operator+=(const dvec3& rhs);
    dvec3 operator+(const dvec3& rhs) const;

    dvec3 operator-=(const dvec3& rhs);
    dvec3 operator-(const dvec3& rhs) const;

    dvec3 operator*=(double scalar);
    dvec3 operator/=(double scalar);

private:
    // testing against opengl operators
    void pad0(){
        _padding = 0.0;
    }

//constants
public:
    static const dvec3 one;
    static const dvec3 zero;
};


struct dmat3{
    dvec3 c0;
    dvec3 c1;
    dvec3 c2;

    static const dmat3 identity;
};

