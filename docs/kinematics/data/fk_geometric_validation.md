# FK geometric validation

For each configuration the tool0 position is derived by hand from the link lengths
(UR3e DH: d1 = 0.15185, a2 = -0.24355, a3 = -0.2132, d4 = 0.13105, d5 = 0.08535,
d6 = 0.0921 m) and compared with the final transformation matrix $T^0_6 = A_1 \cdots A_6$
and with the URDF tree used by Gazebo.

## 1. zero: arm stretched along -x

q = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] deg

Hand derivation: x = a2 + a3,  y = -(d4 + d6),  z = d1 - d5  ->  p = [-0.45675, -0.22315, 0.0665] m; tool z-axis along [0, -1, 0]

$$T^0_6 = \begin{bmatrix}
 1.00000 &  0.00000 &  0.00000 & -0.45675 \\
 0.00000 &  0.00000 & -1.00000 & -0.22315 \\
 0.00000 &  1.00000 &  0.00000 &  0.06650 \\
 0.00000 &  0.00000 &  0.00000 &  1.00000
\end{bmatrix}$$

|p(T) - p_hand| = 0.0e+00 mm, |p(T) - p_URDF| = 5.8e-08 mm, tool z-axis from T = [0.0, -1.0, 0.0]

## 2. upright: arm vertical

q = [0.0, -90.0, 0.0, -90.0, 0.0, 0.0] deg

Hand derivation: x = 0,  y = -(d4 + d6),  z = d1 - a2 - a3 + d5  ->  p = [0.0, -0.22315, 0.69395] m; tool z-axis along [0, -1, 0]

$$T^0_6 = \begin{bmatrix}
-1.00000 &  0.00000 &  0.00000 &  0.00000 \\
 0.00000 &  0.00000 & -1.00000 & -0.22315 \\
 0.00000 & -1.00000 &  0.00000 &  0.69395 \\
 0.00000 &  0.00000 &  0.00000 &  1.00000
\end{bmatrix}$$

|p(T) - p_hand| = 6.8e-14 mm, |p(T) - p_URDF| = 1.0e-07 mm, tool z-axis from T = [-0.0, -1.0, 0.0]

## 3. L-shape, tool down (exact HOME)

q = [0.0, -90.0, 90.0, -90.0, -90.0, 0.0] deg

Hand derivation: x = a3 - d5,  y = -d4,  z = d1 - a2 - d6  ->  p = [-0.29855, -0.13105, 0.3033] m; tool z-axis along [0, 0, -1]

$$T^0_6 = \begin{bmatrix}
 0.00000 &  1.00000 &  0.00000 & -0.29855 \\
 1.00000 &  0.00000 &  0.00000 & -0.13105 \\
 0.00000 &  0.00000 & -1.00000 &  0.30330 \\
 0.00000 &  0.00000 &  0.00000 &  1.00000
\end{bmatrix}$$

|p(T) - p_hand| = 6.2e-14 mm, |p(T) - p_URDF| = 3.6e-08 mm, tool z-axis from T = [0.0, -0.0, -1.0]

## 4. zero, base turned +90 deg

q = [90.0, 0.0, 0.0, 0.0, 0.0, 0.0] deg

Hand derivation: x = d4 + d6,  y = a2 + a3,  z = d1 - d5  ->  p = [0.22315, -0.45675, 0.0665] m; tool z-axis along [1, 0, 0]

$$T^0_6 = \begin{bmatrix}
 0.00000 &  0.00000 &  1.00000 &  0.22315 \\
 1.00000 &  0.00000 &  0.00000 & -0.45675 \\
 0.00000 &  1.00000 &  0.00000 &  0.06650 \\
 0.00000 &  0.00000 &  0.00000 &  1.00000
\end{bmatrix}$$

|p(T) - p_hand| = 5.6e-14 mm, |p(T) - p_URDF| = 5.8e-08 mm, tool z-axis from T = [1.0, -0.0, 0.0]
