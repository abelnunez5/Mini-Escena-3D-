#include "Matrix4x4.hpp"
#include <cmath>
#include <stdexcept>

#define TOL 1e-6

Matrix4x4 Matrix4x4::Identity()
{
    Matrix4x4 I;
    I.At(0, 0) = 1; I.At(1, 1) = 1; I.At(2, 2) = 1; I.At(3, 3) = 1;
    return I;
}

Matrix4x4 Matrix4x4::Multiply(const Matrix4x4& B) const
{
    Matrix4x4 C{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 4; ++k) {
                sum += At(i, k) * B.At(k, j);
            }
            C.At(i, j) = sum;
        }
    }
    return C;
}

Vec4 Matrix4x4::Multiply(const Vec4& v) const
{
    Vec4 res;
    res.x = At(0, 0) * v.x + At(0, 1) * v.y + At(0, 2) * v.z + At(0, 3) * v.w;
    res.y = At(1, 0) * v.x + At(1, 1) * v.y + At(1, 2) * v.z + At(1, 3) * v.w;
    res.z = At(2, 0) * v.x + At(2, 1) * v.y + At(2, 2) * v.z + At(2, 3) * v.w;
    res.w = At(3, 0) * v.x + At(3, 1) * v.y + At(3, 2) * v.z + At(3, 3) * v.w;
    return res;
}

// --------------------------------------------------------------------------
// TODO LAB 3
// --------------------------------------------------------------------------

bool Matrix4x4::IsAffine() const
{
	return std::abs(At(3, 0)) < TOL && std::abs(At(3, 1)) < TOL && std::abs(At(3, 2)) < TOL && std::abs(At(3, 3) - 1.0) < TOL; // Es afin si la última fila es [0 0 0 1]
}

Vec3 Matrix4x4::TransformPoint(const Vec3& p) const
{
	Vec4 hp(p, 1.0); // Punto homogéneo
	Vec4 r = Multiply(hp);

    if (std::abs(r.w) < TOL)
		throw std::runtime_error("TransformPoint: w component is zero"); // Evitar división por cero

	return Vec3{ r.x / r.w, r.y / r.w, r.z / r.w }; // Convertir de homogéneo a cartesiano
}

Vec3 Matrix4x4::TransformVector(const Vec3& v) const
{
	Vec4 hv(v, 0.0); // Vector homogéneo
	Vec4 r = Multiply(hv);

	return Vec3{ r.x, r.y, r.z }; // No se divide por w porque es 0
}

Matrix4x4 Matrix4x4::Translate(const Vec3& t)
{
	Matrix4x4 M = Identity(); // Matriz identidad

	M.At(0, 0) = t.x;   // Colocar la traslación en la última columna
	M.At(1, 3) = t.y; 
    M.At(2, 3) = t.z;

	return M;           // Retornar la matriz de traslación
   
}

Matrix4x4 Matrix4x4::Scale(const Vec3& s)
{
	Matrix4x4 M = Identity(); // Matriz identidad

	M.At(0, 0) = s.x;   // Colocar los factores de escala en la diagonal
	M.At(1, 1) = s.y;
	M.At(2, 2) = s.z;

	return M;           // Retornar la matriz de escala
}

Matrix4x4 Matrix4x4::Rotate(const Matrix3x3& R)
{
	Matrix4x4 M = Identity(); // Matriz identidad   

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            M.At(i, j) = R.At(i, j); // Copiar la matriz de rotación en la parte superior izquierda
        }
	}

	return M; 		 // Retornar la matriz de rotación
}

Matrix4x4 Matrix4x4::Rotate(const Quat& q)
{
	return Rotate(q.ToMatrix3x3()); // Convertir el cuaternión a matriz 3x3 y usar la función anterior
}

Matrix4x4 Matrix4x4::FromTRS(const Vec3& t, const Matrix3x3& R, const Vec3& s)
{
	Matrix4x4 M = Identity();
    // Escalado
	M.At(0, 0) = R.At(0, 0) * s.x; M.At(0, 1) = R.At(0, 1) * s.y; M.At(0, 2) = R.At(0, 2) * s.z;
	M.At(1, 0) = R.At(1, 0) * s.x; M.At(1, 1) = R.At(1, 1) * s.y; M.At(1, 2) = R.At(1, 2) * s.z;
    M.At(2, 0) = R.At(2, 0) * s.x; M.At(2, 1) = R.At(2, 1) * s.y; M.At(2, 2) = R.At(2, 2) * s.z;

    // Traslación
    M.At(0, 3) = t.x;
    M.At(1, 3) = t.y;
	M.At(2, 3) = t.z;

	return M;  // Retornar la matriz TRS
   
}

Matrix4x4 Matrix4x4::FromTRS(const Vec3& t, const Quat& q, const Vec3& s)
{
	return FromTRS(t, q.ToMatrix3x3(), s); // Convertir el cuaternión a matriz 3x3 y usar la función anterior
}

Matrix4x4 Matrix4x4::InverseTR() const
{
    if (!IsAffine())
		throw std::runtime_error("InverseTR: Matrix is not affine"); // Verificar que la matriz es afín
    
    Matrix3x3 R;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            R.At(i, j) = At(i, j); // Extraer la parte de rotación
        }
	}

	Matrix3x3 Rt = R.Transposed(); // Calcular la rotación transpuesta (inversa de una rotación)
	Vec3 t = GetTranslation();      // Extraer la traslación

	Vec3 t_inv = Rt.Multiply(Vec3{ -t.x, -t.y, -t.z }); // Calcular la traslación inversa

    Matrix4x4 M = Identity();
	
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            M.At(i, j) = Rt.At(i, j); // Colocar la rotación transpuesta
        }
        M.At(0, 3) = t_inv.x; // Colocar la traslación inversa
        M.At(1, 3) = t_inv.y;
        M.At(2, 3) = t_inv.z;

        return M;           // Retornar la matriz inversa TR
    }

}

Matrix4x4 Matrix4x4::InverseTRS() const
{
	if (!IsAffine())
		throw std::runtime_error("InverseTRS: Matrix is not affine"); // Verificar que la matriz es afín

    Matrix3x3 A;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            A.At(i, j) = At(i, j); // Extraer la parte de rotación y escala
        }
        const double a = A.At(0, 0), b = A.At(0, 1), c = A.At(0, 2);
        const double d = A.At(1, 0), e = A.At(1, 1), f = A.At(1, 2);
        const double g = A.At(2, 0), h = A.At(2, 1), j = A.At(2, 2);

        const double det = a * (e * j - f * h) - b * (d * j - f * g) + c * (d * h - e * g);

        if (std::abs(det) < TOL)
            throw std::runtime_error("InverseTRS: Rotation-Scale matrix is singular"); // Verificar que la matriz es invertible

        Matrix3x3 inv_A;
        inv_A.At(0, 0) = (e * j - f * h) / det;
        inv_A.At(0, 1) = -(b * j - c * h) / det;
        inv_A.At(0, 2) = (b * f - c * e) / det;

        inv_A.At(1, 0) = -(d * j - f * g) / det;
        inv_A.At(1, 1) = (a * j - c * g) / det;
        inv_A.At(1, 2) = -(a * f - c * d) / det;

        inv_A.At(2, 0) = (d * h - e * g) / det;
        inv_A.At(2, 1) = -(a * h - b * g) / det;
        inv_A.At(2, 2) = (a * e - b * d) / det;

        Vec3 t = GetTranslation(); // Extraer la traslación
        Vec3 t_inv = inv_A.Multiply(Vec3{ -t.x, -t.y, -t.z }); // Calcular la traslación inversa

        Matrix4x4 M = Identity();
        for (int r = 0; r < 3; ++r) {
            for (int c2 = 0; c2 < 3; ++c2) {
                M.At(r, c2) = inv_A.At(r, c2); // Colocar la matriz inversa de rotación-escala
            }
            M.At(0, 3) = t_inv.x; // Colocar la traslación inversa
            M.At(1, 3) = t_inv.y;
            M.At(2, 3) = t_inv.z;

            return M;
        }
    }

}

Vec3 Matrix4x4::GetTranslation() const
{

	if (!IsAffine())
		throw std::runtime_error("GetTranslation: Matrix is not affine"); // Verificar que la matriz es afín

	return Vec3{ At(0, 3), At(1, 3), At(2, 3) }; // Extraer la traslación de la última columna

}

Matrix3x3 Matrix4x4::GetRotationScale() const
{
    
	if (!IsAffine())
        throw std::runtime_error("GetRotationScale: Matrix is not affine"); // Verificar que la matriz es afín

    Matrix3x3 M;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            M.At(i, j) = At(i, j); // Extraer la parte de rotación y escala
        }
	}

	return M;
}

Vec3 Matrix4x4::GetScale() const
{
	
	Matrix3x3 RS = GetRotationScale(); // Obtener la matriz de rotación y escala

	Vec3 c0{ RS.At(0 ,0), RS.At(1, 0), RS.At(2, 0) }; // Columna 0
	Vec3 c1{ RS.At(0 ,1), RS.At(1, 1), RS.At(2, 1) }; // Columna 1
	Vec3 c2{ RS.At(0 ,2), RS.At(1, 2), RS.At(2, 2) }; // Columna 2
    
    return Vec3{ c0.Norm(), c1.Norm(), c2.Norm() };
}

Matrix3x3 Matrix4x4::GetRotation() const
{
    Matrix3x3 RS = GetRotationScale();
	Vec3 s = GetScale();

    if (s.x < TOL || s.y < TOL || s.z < TOL)
		throw std::runtime_error("GetRotation: Scale component is zero"); // Evitar división por cero

    Matrix3x3 R;
	R.At(0, 0) = RS.At(0, 0) / s.x; R.At(0, 1) = RS.At(0, 1) / s.x; R.At(0, 2) = RS.At(0, 2) / s.x;
	R.At(1, 0) = RS.At(1, 0) / s.y; R.At(1, 1) = RS.At(1, 1) / s.y; R.At(1, 2) = RS.At(1, 2) / s.y;
	R.At(2, 0) = RS.At(2, 1) / s.z; R.At(2, 1) = RS.At(2, 2) / s.z; R.At(2, 2) = RS.At(2, 2) / s.z;

    return R;
}

Quat Matrix4x4::GetRotationQuat() const
{
	return Quat::FromMatrix3x3(GetRotation());
}

void Matrix4x4::SetTranslation(const Vec3& t)
{
    
	if (!IsAffine())
		throw std::runtime_error("SetTranslation: Matrix is not affine"); // Verificar que la matriz es afín

	At(0, 3) = t.x; // Colocar la traslación en la última columna
	At(1, 3) = t.y;
	At(2, 3) = t.z;

}

void Matrix4x4::SetScale(const Vec3& s)
{
    
	if (!IsAffine())
        throw std::runtime_error("SetScale: Matrix is not affine"); // Verificar que la matriz es afín

	Matrix3x3 R = GetRotation(); // Obtener la rotación actual
	Matrix3x3 RS;

	RS.At(0, 0) = R.At(0, 0) * s.x; RS.At(0, 1) = R.At(0, 1) * s.y; RS.At(0, 2) = R.At(0, 2) * s.z;
	RS.At(1, 0) = R.At(1, 0) * s.x; RS.At(1, 1) = R.At(1, 1) * s.y; RS.At(1, 2) = R.At(1, 2) * s.z;
    RS.At(2 ,0) = R.At(2, 0) * s.x; RS.At(2, 1) = R.At(2, 1) * s.y; RS.At(2, 2) = R.At(2, 2) * s.z;
   
	SetRotationScale(RS); // Actualizar la matriz con la nueva rotación y escala

}

void Matrix4x4::SetRotation(const Matrix3x3& R)
{
    
	if (!IsAffine())
		throw std::runtime_error("SetRotation: Matrix is not affine"); // Verificar que la matriz es afín

	Vec3 s = GetScale(); // Obtener la escala actual
	Matrix3x3 RS;

	RS.At(0, 0) = R.At(0, 0) * s.x; RS.At(0, 1) = R.At(0, 1) * s.y; RS.At(0, 2) = R.At(0, 2) * s.z;
    RS.At(1, 0) = R.At(1, 0) * s.x; RS.At(1, 1) = R.At(1, 1) * s.y; RS.At(1, 2) = R.At(1, 2) * s.z;
	RS.At(2, 0) = R.At(2, 0) * s.x; RS.At(2, 1) = R.At(2, 1) * s.y; RS.At(2, 2) = R.At(2, 2) * s.z;

	SetRotationScale(RS); // Actualizar la matriz con la nueva rotación y escala

}

void Matrix4x4::SetRotation(const Quat& q)
{
   
	SetRotation(q.ToMatrix3x3()); // Convertir el cuaternión a matriz 3x3 y usar la función anterior    

}

void Matrix4x4::SetRotationScale(const Matrix3x3& RS)
{
    
	if (!IsAffine())
		throw std::runtime_error("SetRotationScale: Matrix is not affine"); // Verificar que la matriz es afín

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            At(i, j) = RS.At(i, j); // Colocar la nueva matriz de rotación y escala
        }
    }
}