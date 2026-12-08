%% Optional checks. Run this script on its own with the supplied defaults.
problem_2
assert(numel(sim.t)==1001 && sim.t(end)==10)
assert(norm(sim.e(:,1)-[0.4;-0.45;0.2;0.15]) < 1e-12)
assert(norm(sim.v(:,1)-16*sim.e(:,1)) < 1e-12)
assert(norm(sim.u(:,1)-sim.v(:,1)/3) < 1e-12)
atRest = robust_controller(qd,zeros(4,1),qd,p,pf,lambda,delta,beta);
assert(norm(atRest-G_fun(qd,p)) < 1e-12)
expected = [0.06789658;0.07721731;0.03930000;0.02444747];
assert(max(abs(rmse-expected)) < 1e-5,'Check model version or changed defaults.');

% Identical gains, initial state, friction compensation and plant in each pair.
fprintf('\nAll-sample RMSE in radians. Peak is maximum absolute torque across all joints.\n');
fprintf('alpha  correction       J1       J2       J3       J4     peak (N m)\n');
for a = [0.8 1.0 1.2]
    for bound = [0 delta]
        trial = simulate_task2(q0,qd,p,pf,lambda,bound,beta,a,Ts,nSub);
        err = sqrt(mean(trial.e.^2,2));
        fprintf(' %.1f       %d      %8.5f %8.5f %8.5f %8.5f    %8.4f\n', ...
            a,bound>0,err(1),err(2),err(3),err(4),max(abs(trial.tau(:))));
    end
end

% Hold controller timing fixed. Only refine numerical integration.
fine = simulate_task2(q0,qd,p,pf,lambda,delta,beta,alpha,Ts,2*nSub);
change = max(abs(sqrt(mean(fine.e.^2,2)) - rmse));
fprintf('Largest RMSE change when doubling plant substeps: %.3e rad\n',change);
assert(change < 1e-5)
