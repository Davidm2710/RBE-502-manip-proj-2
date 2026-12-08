%% RBE 502 Project 2, Task 2. Run this script for simulation only.
% Adapted from the course forward_dynamics.m. No hardware or SDK needed.
here = fileparts(mfilename('fullpath'));
addpath(here,fullfile(here,'generated_dynamics'));
R = load(fullfile(here,'Identification','identification_result.mat'));
params = R.x_opt_vec(:);
geometry = R.p(:);
p = [geometry(1:6); params(1:16); R.id_info.g];
pf = params(17:20);

%% Prescribed conditions and chosen design
q0 = [0.10; 0.10; 0.10; 0];
qd = [0.50; -0.35; 0.30; 0.15];
Ts = 0.01;                         % one controller update every 10 ms
nSub = 10;                         % ten plant steps per controller update
lambda = 4;                        % 1/s, Kp = 16*I, Kd = 8*I
delta = 0.25;                      % covers alpha from 0.8 through 1.2
beta = 0.05;                       % seconds, smooths the correction
alpha = 1.20;                      % chosen plant has 20 percent more inertia

% Check the assumptions behind the continuous-time proof in the guide.
assert(abs(1 - 1/alpha) <= delta + 1e-12, 'Mismatch exceeds design bound.');
assert(5*delta*beta*lambda < 2, 'Sufficient stability condition failed.');

%% Run the experiment. Inspect sim.s, sim.v and sim.u in the workspace.
sim = simulate_task2(q0,qd,p,pf,lambda,delta,beta,alpha,Ts,nSub);
[rmse,final_error] = show_joint_errors(sim.t,sim.q,qd,'Task 2 simulation');

%% The other three required figures
signals = {sim.q, sim.q_dot, sim.tau};
names = {'Joint position','Joint velocity','Commanded torque'};
units = {'Angle (rad)','Velocity (rad/s)','Torque (N m)'};
for fig = 1:3
    figure('Name',names{fig},'Color','w');
    for i = 1:4
        subplot(2,2,i)
        plot(sim.t, signals{fig}(i,:), 'LineWidth',1.4)
        if fig == 1
            hold on
            plot(sim.t,qd(i)*ones(size(sim.t)),'k--','LineWidth',1.1)
            legend('Simulated','Desired','Location','best')
        end
        grid on
        title(sprintf('Joint %d',i))
        xlabel('Time (s)')
        ylabel(units{fig})
    end
end
% For later overlays, keep sim with its settings, e.g. save('sim_task2.mat','sim').
