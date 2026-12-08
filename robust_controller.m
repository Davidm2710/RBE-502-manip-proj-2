function [tau, u, v, s] = robust_controller(q, q_dot, qd, p, pf, lambda, delta, beta)
% Constant target. Inputs are four joint angles (rad), rates (rad/s),
% the target (rad), identified parameters, and three design constants.
% Only tau (N*m) is needed by the robot. The other outputs help with study.

q = q(:);
q_dot = q_dot(:);
qd = qd(:);

% 1. Positive error means the target angle is larger than our angle.
e = qd - q;
e_dot = -q_dot;                   % desired joint velocity is zero

% 2. Nominal acceleration. Expanding gives lambda^2*e + 2*lambda*e_dot.
s = e_dot + lambda*e;
v = lambda*e_dot + lambda*s;

% 3. Robust acceleration. Bound ||I - M_actual \ M_nominal||_2 by delta.
% beta (seconds) makes the direction change continuously near s = 0.
% With delta = 0 this is the matched-gain computed torque baseline.
rho = delta/(1-delta) * norm(v);
den = max(norm(s), beta*norm(v));
if den == 0                       % s and v both vanish at the goal
    u = zeros(4,1);
else
    u = rho * s / den;
end

% 4. Only the nominal dynamics are available to the controller.
M = M_fun(q,p);
C = C_fun(q,q_dot,p);
G = G_fun(q,p);
friction = ViscousFriction_fun(q_dot,pf);
tau = M*(v + u) + C*q_dot + G + friction;
end
