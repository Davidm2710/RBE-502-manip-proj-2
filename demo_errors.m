% Run immediately after either complete robot trial.
% Supply t (logged seconds), q_rad (4 by N measured angles in radians),
% and qd (four desired angles in radians). Keep only valid logged columns.
% For N by 4 data in degrees, set q_rad = deg2rad(q_deg.') first.
[rmse, final_error, tracking_error] = show_joint_errors(t, q_rad, qd, 'Robot run');
