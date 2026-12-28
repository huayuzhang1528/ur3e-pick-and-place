# Symbolic DH transforms of the UR3e

$A_i = \mathrm{Rot}_z(\theta_i)\,\mathrm{Trans}_z(d_i)\,\mathrm{Trans}_x(a_i)\,\mathrm{Rot}_x(\alpha_i)$, $c_i=\cos\theta_i$, $s_i=\sin\theta_i$

$$A_1 = \left[\begin{matrix}c_{1} & 0 & s_{1} & 0\\s_{1} & 0 & - c_{1} & 0\\0 & 1 & 0 & \frac{3037}{20000}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_2 = \left[\begin{matrix}c_{2} & - s_{2} & 0 & - \frac{4871 c_{2}}{20000}\\s_{2} & c_{2} & 0 & - \frac{4871 s_{2}}{20000}\\0 & 0 & 1 & 0\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_3 = \left[\begin{matrix}c_{3} & - s_{3} & 0 & - \frac{533 c_{3}}{2500}\\s_{3} & c_{3} & 0 & - \frac{533 s_{3}}{2500}\\0 & 0 & 1 & 0\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_4 = \left[\begin{matrix}c_{4} & 0 & s_{4} & 0\\s_{4} & 0 & - c_{4} & 0\\0 & 1 & 0 & \frac{2621}{20000}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_5 = \left[\begin{matrix}c_{5} & 0 & - s_{5} & 0\\s_{5} & 0 & c_{5} & 0\\0 & -1 & 0 & \frac{1707}{20000}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$A_6 = \left[\begin{matrix}c_{6} & - s_{6} & 0 & 0\\s_{6} & c_{6} & 0 & 0\\0 & 0 & 1 & \frac{921}{10000}\\0 & 0 & 0 & 1\end{matrix}\right]$$

$$T_0^6 = A_1 A_2 A_3 A_4 A_5 A_6$$
