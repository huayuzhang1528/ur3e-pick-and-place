# Geometric Jacobian of the UR3e

All six joints are revolute. With $z_{i-1}$ and $o_{i-1}$ the z-axis and origin of DH frame
$i-1$ (from $T^0_{i-1}$) and $o_e$ the tool point, column $i$ is

$$J_i = \begin{bmatrix} z_{i-1} \times (o_e - o_{i-1}) \\ z_{i-1} \end{bmatrix},\qquad \begin{bmatrix} v \\ \omega \end{bmatrix} = J(q)\,\dot q .$$

Rows 1-3 give the linear velocity of the tool point, rows 4-6 its angular velocity, both in `base`.

## J at HOME = [0.0, -90.0, 90.0, -90.0, -90.0, 0.0] deg, tool point = tool0 (flange)

$$
\begin{bmatrix}
  0.1311 &  -0.1514 &   0.0922 &   0.0922 &  -0.0000 &  -0.0000 \\
 -0.2987 &  -0.0000 &  -0.0000 &  -0.0000 &  -0.0921 &  -0.0000 \\
  0.0000 &  -0.2987 &  -0.2985 &  -0.0853 &   0.0001 &   0.0000 \\
  0.0000 &   0.0000 &   0.0000 &   0.0000 &  -1.0000 &   0.0008 \\
  0.0000 &  -1.0000 &  -1.0000 &  -1.0000 &  -0.0000 &  -0.0008 \\
  1.0000 &   0.0000 &   0.0000 &   0.0000 &  -0.0008 &  -1.0000
\end{bmatrix}
$$

## J at HOME, tool point = Robotiq Hand-E TCP (156.5 mm along tool z)

$$
\begin{bmatrix}
  0.1312 &   0.0051 &   0.2487 &   0.2487 &  -0.0000 &   0.0000 \\
 -0.2985 &  -0.0000 &  -0.0000 &  -0.0000 &  -0.2486 &  -0.0000 \\
  0.0000 &  -0.2985 &  -0.2984 &  -0.0852 &   0.0002 &   0.0000 \\
  0.0000 &   0.0000 &   0.0000 &   0.0000 &  -1.0000 &   0.0008 \\
  0.0000 &  -1.0000 &  -1.0000 &  -1.0000 &  -0.0000 &  -0.0008 \\
  1.0000 &   0.0000 &   0.0000 &   0.0000 &  -0.0008 &  -1.0000
\end{bmatrix}
$$

Only the linear rows change: $J_{v,TCP} = J_{v,6} - [r]_\times J_\omega$ with $r = o_{TCP} - o_6$.
At HOME: det J = 1.551e-02, cond(J) = 15.1 (far from singular).

## Check: analytic J vs finite differences of the FK, 500 random configurations

max |J_analytic - J_numeric| = 3.54e-08 (step 1e-7 rad), median 1.80e-08.
