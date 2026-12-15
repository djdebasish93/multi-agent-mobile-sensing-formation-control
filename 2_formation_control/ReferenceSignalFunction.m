% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
function [yr, t, xr, pr] = ReferenceSignalFunction(n, m, t0, tf, dt, pr0, vr0)

% n -- number of agents
% m -- number of dofs
% t0 -- start time
% tf -- end time
% dt -- time difference
% pr0 -- initial position
% vr0 -- initial velocity


t = t0:dt:tf;

xr0 = [pr0, vr0];

Ar = [zeros(n,n), eye(n); zeros(n,n), zeros(n,n)];
Ar = kron(Ar, eye(m));
Br = [zeros(n,n); eye(n)];
Br = kron(Br, eye(m));
Cr = zeros(1, 2*n*m);
Dr = 0;

r_system = ss(Ar, Br, Cr, Dr);
ur = zeros(length(t), n*m);

[yr, t, xr] = lsim(r_system, ur, t, xr0);

pr = xr(:,1:n*m) ;

end

