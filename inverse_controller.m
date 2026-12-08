function [torque, e] = inverse_controller(p, q, q_d, q_dot)

    e = q_d - q; 
    e_dot = - q_dot; % desired joint vel is 0

    Kp = diag([300 300 300 300]); %TODO: TUNE 
    Kd = diag([20 20 20 20]); 

    torque = M_fun(q, p) * (Kd * e_dot + Kp * e) + C_fun(q, q_dot, p)*q_dot + G_fun(q, p); % desired acceleration is 0

end