# MATLAB SO(3) utilities

Use `aces.so3` for [active rotations](../../../../docs/theory/rigid-body.md#euler-angles), rotation vectors and their Jacobians. The functions take finite real `single` or `double` arrays. Vectors are 3-by-1 columns and matrices are 3-by-3. Rotation vectors use radians. See the [notation reference](../../../../NOTATION.md#general-mathematical-symbols-and-operators) for the SO(3) operators.

## Rotations and rotation vectors

Use the qualified names `aces.so3.exp` and `aces.so3.log` to distinguish these maps from MATLAB’s element-wise functions. The direction of `phi` gives the rotation axis and its norm gives the angle in radians. For Euler angles and unit quaternions, use the [rigid-body attitude representations](../+rigidbody/CODE.md#attitude-conversions).

For example, a positive quarter-turn around the down axis maps north to east.

```matlab
phi = [0; 0; pi/2];
R = aces.so3.exp(phi);
assert(norm(R*[1; 0; 0] - [0; 1; 0]) < 1e-14)
assert(norm(aces.so3.log(R) - phi) < 1e-14)
```

| Call | Result |
| --- | --- |
| `aces.so3.hat(a)` | Skew-symmetric cross-product matrix of `a` |
| `aces.so3.vee(A)` | Vector associated with the skew-symmetric part of `A` |
| `aces.so3.exp(phi)` | Rotation equivalent to `expm(aces.so3.hat(phi))` |
| `aces.so3.log(R)` | Principal rotation vector of length at most $\pi$ |

`aces.so3.mustBeRotationMatrix(R)` requires a positive determinant and accepts an orthogonality residual `norm(R.'*R - eye(3),'fro')` up to `sqrt(eps(class(R)))`. A nonpositive determinant or excessive residual raises `aces:InvalidRotation`. Both `aces.so3.log` and the built-in attitude representations’ `fromRotationMatrix` methods call this validator.

`aces.so3.log` returns the principal rotation vector, so a round trip through `exp` and `log` can change `phi` when its norm exceeds $\pi$. At a half-turn the axis sign is ambiguous. When the skew part is indistinguishable from zero near $\pi$, the first largest-magnitude axis component is chosen positive. Crossing this branch cut can reverse the sign of the principal vector.

## Choosing a Jacobian

For a body-to-inertial rotation `R_IB = aces.so3.exp(phi)`, choose the **right Jacobian** for a body-frame angular velocity and the **left Jacobian** for its inertial components. Each Jacobian maps rotation-vector rates to angular velocity. Use the corresponding inverse to recover the rates. These conventions follow the [rigid-body kinematics](../../../../docs/theory/rigid-body.md#rigid-body-kinematics) and [Solà, Deray and Atchuthan, Appendix B, equations 143–146](https://arxiv.org/pdf/1812.01537#page=15).

```matlab
phi = [0.3; -0.2; 0.1];
R_IB = aces.so3.exp(phi);
omega = [0.5; 0.1; -0.4];
phi_dot = aces.so3.rightJacobianInverse(phi)*omega;
omega_I = aces.so3.leftJacobian(phi)*phi_dot;
assert(norm(omega_I - R_IB*omega) < 1e-14)
assert(norm(aces.so3.leftJacobianInverse(phi)*omega_I - phi_dot) < 1e-14)
assert(norm(aces.so3.rightJacobian(phi)*phi_dot - omega) < 1e-14)
```

All four Jacobian functions return the identity at zero and use series expansions for small angles. At nonzero multiples of $2\pi$ both Jacobians are singular. Outside the small-angle branch, the inverse functions raise `aces:SingularJacobian` when `abs(sin(theta/2)) <= eps(theta)`, where `theta = norm(phi)`. Near these singularities, small errors in angular velocity can produce large errors in the recovered rates.

## API reference

::: +aces.so3
    handler: matlab
    options:
      heading_level: 3
      show_root_toc_entry: false
      show_signature: true
      show_source: false
