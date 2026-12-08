function out = simulate_task2(q0, qd, p, pf, lambda, delta, beta, alpha, Ts, nSub)
% Adapted from lfrecalde1/OpenManipulator-X/forward_dynamics.m.
% alpha is private to the simulated plant. Torque is held for the whole Ts.
tf = 10;
t = 0:Ts:tf;
N = length(t);
assert(abs(t(end)-tf) < 1e-10 && Ts > 0, 'Ts must divide 10 s.');
assert(alpha > 0 && lambda > 0 && delta >= 0 && delta < 1 && beta > 0);
assert(nSub >= 1 && nSub == fix(nSub));
h = Ts/nSub;

% Each column is one sample. x = [q; q_dot] is an eight-element column.
x = zeros(8,N);
x(1:4,1) = q0(:);                  % initial velocity stays zero
tau = zeros(4,N);
u = zeros(4,N);
v = zeros(4,N);
s = zeros(4,N);
for k = 1:N
    [tau(:,k), u(:,k), v(:,k), s(:,k)] = robust_controller( ...
        x(1:4,k), x(5:8,k), qd, p, pf, lambda, delta, beta);
    if k == N
        break                      % log the last command, stop at t = 10
    end

    % Reevaluate the plant at each RK4 stage with the same input torque.
    f = @(z) plant(z, tau(:,k), p, pf, alpha);
    z = x(:,k);
    for j = 1:nSub
        k1 = f(z);
        k2 = f(z + h*k1/2);
        k3 = f(z + h*k2/2);
        k4 = f(z + h*k3);
        z = z + h*(k1 + 2*k2 + 2*k3 + k4)/6;
    end
    assert(all(isfinite(z)), 'Nonfinite state at t = %g s.', t(k+1));
    x(:,k+1) = z;
end
out.t = t;
out.q = x(1:4,:);
out.q_dot = x(5:8,:);
out.qd = qd(:);
out.e = qd(:) - out.q;
out.tau = tau;
out.s = s;
out.v = v;
out.u = u;
out.settings = struct('lambda',lambda,'delta',delta,'beta',beta, ...
    'alpha',alpha,'Ts',Ts,'nSub',nSub);
end

function x_dot = plant(x, tau, p, pf, alpha)
q = x(1:4);
q_dot = x(5:8);
M_actual = alpha*M_fun(q,p);       % the ONLY intentional model mismatch
C = C_fun(q,q_dot,p);
G = G_fun(q,p);
friction = ViscousFriction_fun(q_dot,pf);
q_ddot = M_actual \ (tau - C*q_dot - G - friction);
x_dot = [q_dot; q_ddot];
end
