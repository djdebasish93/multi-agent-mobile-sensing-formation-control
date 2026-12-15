% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

%% basic system

% double-integrator (position and velocity known)
% undirected graph (could be extended to directed)
% fixed topology (could be extended to switching topologies)
% 1D (only applied on bridge) - could be extended to 2D and 3D problems
% continuous time 
% formation seeking problem

% number of agents (5 from the left end of the bridge and 5 from the right end)
n = 6; 

% number of degrees of freedom (1D problem)
m = 1;

% Laplacian matrix

L = [ 1  -1  0    0   0   0 ;...
        -1   2  -1   0   0   0 ;...
         0   -1   2   -1  0   0 ;...
         0    0    -1  2  -1  0 ;...
         0    0    0   -1  2  -1 ;...
         0    0    0    0  -1  1];
               
% L = [small_L, zeros(5); zeros(5), small_L];

% introducing leader (leader is R1 and R6)

H = diag([1 0 0 0 0 0]);

% H = diag([0 0 1 0 0 0 0 1 0 0]);
% H = diag([0 0 0 0 1 0 0 0 0 1]);

g_p = 1;
g_v = 1;

% closed-loop system matrices
Gamma = [zeros(n),  eye(n);   -g_p*(L+H),   -g_v*(L+H)];
A = kron(Gamma, eye(m));

Beta = [zeros(n),  eye(n);   g_p*(L+H),  g_v*(L+H)];
B = kron(Beta, eye(m));

C = zeros(1, 2*n*m);

D = 0;

% creates continuous state-space system
cl_system = ss(A, B, C, D);


%% reference signal (first pass)

dt = 0.01;

t0_1 = 0;
tf_1 = 6;

% reference signal
% pr0_1 = [20, 16, 12, 8, 4, ...
%             30, 33, 37, 42, 46];
        
% pr0_1 = [3, 10, 18, 25, 36, 43]
% rng(1); LHS = lhsdesign(n, 1)
% pr0_1 = 3+LHS

rng(53); 
pr0_1 = lhsdesign(n,1)*43;
% pr0_1 = lhsdesign(n,1)*43+1;
pr0_1 = sort(pr0_1, 'descend')';

% velocity is 5 m/sec
% vr0_1 = 1*[ones(1, m*n/2), -ones(1, m*n/2)];

% vr0_1 = ones(1, m*n);
vr0_1 = [1 1.1 1.4 1.6 1.2 1.1];
% vr0_1 = [1 2 2 2 2 1];

% vr0_1 = [1, 0.9, 0.8, 0.7, 0.6, -1, -0.9, -0.8, -0.7, -0.6];

% 5 HAS LOTS OF ERROR

[yr_1, t_1, xr_1, pr_1] = ReferenceSignalFunction(n, m, t0_1, tf_1, dt, pr0_1, vr0_1);



%% reference signal (second pass)

t0_2 = t0_1;
tf_2 = tf_1;

pr0_2 = pr_1(end, :);
vr0_2 = -vr0_1;

[yr_2, ~, xr_2, pr_2] = ReferenceSignalFunction(n, m, t0_2, tf_2, dt, pr0_2, vr0_2);

% return

%% LONG CODE

% %% reference signal (3rd pass)
% 
% xr_3 = xr_1;
% xr_5 = xr_1;
% xr_7 = xr_1;
% xr_9 = xr_1;
% xr_11 = xr_1;
% xr_13 = xr_1;
% xr_15 = xr_1;
% xr_17 = xr_1;
% 
% 
% %% reference signal (4th pass)
% 
% xr_4 = xr_2;
% xr_6 = xr_2;
% xr_8 = xr_2;
% xr_10 = xr_2;
% xr_12 = xr_2;
% xr_14 = xr_2;
% xr_16 = xr_2;
% 
% %% controlled position (first pass)
% 
% p0_1 = pr0_1;
% 
% v0_1 = 0*rand(1, n*m);
% 
% % intial condition
% x0_1 = [p0_1 v0_1];
% 
% 
% % agents system
% [y_cl_1, t_1, x_cl_1] = lsim(cl_system, xr_1, t_1, x0_1) ;
% p_1 = x_cl_1(:,1:n*m) ;
% v_1 = x_cl_1(:,n*m+1:2*n*m) ;
% 
% 
% %% controlled position (second pass)
% 
% p0_2 = p_1(end, :);
% v0_2 = v_1(end, :);
% 
% x0_2 = [p0_2, v0_2];
% 
% [y_cl_2, ~, x_cl_2] = lsim(cl_system, xr_2, t_1, x0_2);
% 
% p_2 = x_cl_2(:,1:n*m) ;
% v_2 = x_cl_2(:,n*m+1:2*n*m) ;
% 
% 
% %% controlled position (3rd pass)
% 
% 
% p0_3 = p_2(end, :);
% v0_3 = v_2(end, :);
% 
% x0_3 = [p0_3, v0_3];
% 
% [y_cl_3, ~, x_cl_3] = lsim(cl_system, xr_3, t_1, x0_3);
% 
% p_3 = x_cl_3(:,1:n*m) ;
% v_3 = x_cl_3(:,n*m+1:2*n*m) ;
% 
% 
% %% controlled position (4th pass)
% 
% 
% p0_4 = p_3(end, :);
% v0_4 = v_3(end, :);
% 
% x0_4 = [p0_4, v0_4];
% 
% [y_cl_4, ~, x_cl_4] = lsim(cl_system, xr_4, t_1, x0_4);
% 
% p_4 = x_cl_4(:,1:n*m) ;
% v_4 = x_cl_4(:,n*m+1:2*n*m) ;



%% Alternative automatization

p0_1 = pr0_1;
v0_1 = 0*rand(1, n*m);
[~, ~, x_cl_1] = lsim(cl_system, xr_1, t_1, [p0_1, v0_1]) ;

X_reqd(:,:,1) = x_cl_1;

for i=1:8
    [~, ~, X_reqd(:,:,2*i)] = lsim(cl_system, xr_2, t_1, X_reqd(end,:,2*i-1));
    [~, ~, X_reqd(:,:,2*i+1)] = lsim(cl_system, xr_1, t_1, X_reqd(end,:,2*i));
end

X_reqd_trim = X_reqd(2:end, :, :);
C = permute(X_reqd_trim, [1 3 2]);
X_reqd_unfold = reshape(C, [], size(X_reqd_trim, 2), 1);
% X_reqd_final = [[p0_1, v0_1]; X_reqd_unfold];

p_Alternative_All = [p0_1; X_reqd_unfold(:,1:n*m)] ;


%% All position

% p_ref_All = [xr_1(:, 1:n*m); xr_2(2:end, 1:n*m); xr_3(2:end, 1:n*m); xr_4(2:end, 1:n*m)];
t_All = 0:dt:102;
% 
% p_actual_All = [x_cl_1(:, 1:n*m); x_cl_2(2:end, 1:n*m); x_cl_3(2:end, 1:n*m); x_cl_4(2:end, 1:n*m)];
% 
% Err_in_pos = p_ref_All - p_actual_All;
% Err_in_pos_norm = vecnorm(Err_in_pos, 2, 2);
% Err_in_vehicle_norm = vecnorm(Err_in_pos, 2, 1);

Approx_p_actual_All = round(p_Alternative_All, 2);

% figure;
% subplot(211)
% plot(t_All, Err_in_pos_norm)
% 
% subplot(212)
% plot(1:6, Err_in_vehicle_norm)

figure;
for i = 1:6
%     plot(p_actual_All(:,i), t_All);
%     hold on
    plot(p_Alternative_All(:,i), t_All);
    hold on
    
end
xlim([0 50])

VehiclePositionIndex_2 = round(Approx_p_actual_All/0.01+1);

save VehiclePositionIndex_2_lhs_3.mat VehiclePositionIndex_2