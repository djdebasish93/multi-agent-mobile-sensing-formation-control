% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

load VertAccSplineInterpNew.mat

VertAccWork = VertAccSplineInterpNew(10001:end, :);

L=50; % total length of the beam is 10 m
Nel=5000; % say the number of elements in the finite element modelling
h=L/Nel;        %length of each element in meter
SpatialFunction=0:h:L;

load D_Interp.mat
Binv = normc(D_Interp);

% load VehiclePositionIndex_2.mat
% load VehiclePositionIndex_2_lhs_2.mat
load VehiclePositionIndex_2_lhs_3.mat

VehiclePositionIndex = VehiclePositionIndex_2;

K = size(VehiclePositionIndex, 2);      % total sensor number

% Instance = 1300;
% Instance = 2580;
% Instance = 20;
% q = VehiclePositionIndex(Instance, :);

% SensorNo=10;
% 
% K=SensorNo;
% T_sense=SpatialFunction(q(1:K));
% q_select=[1, q(1:K), Nel+1];

% %creating measurement matrix
% A=Binv(q_select,:);

Scale= 10^5; % previously for disp the scaling was 10^8

% WorkingWith=VertAccSplineInterpNew(Instance, 1:end)*Scaling;
% y=(WorkingWith(q_select))';
% Y_sense=WorkingWith( q(1:K));




% q = VehiclePositionIndex(Instance, :);
% q_select=[1, q(1:K), Nel+1];
% 
% %creating measurement matrix
% A=Binv(q_select,:);
% 
% 
% WorkingWithAll=VertDispResp(:, 1:end)*Scale;
% y_All=WorkingWithAll(:, q_select);
% Y_sense_All=WorkingWithAll(:, q(1:K));

% for i=1:3
for i=1:size(VertAccWork,1)
    
    Instance = i;
    
q = VehiclePositionIndex(Instance, :);
q_select=[1, q(1:K), Nel+1];

%creating measurement matrix
A=Binv(q_select,:);


WorkingWithAll = VertAccWork(Instance, 1:end)*Scale;
y_All=WorkingWithAll(:, q_select);
Y_sense_All=WorkingWithAll(:, q(1:K));


y=y_All';

% lambda=0.08; 

lambda=0.01; % if lambda is reduced, then it is spitting up more non-zero coefficient ( hence if you are using more no of sensors, try to increase the value of lambda)
% lambda=3; 

rel_tol=0.01;     % study the variation in lambda
[xp, status]=l1_ls(A, y, lambda, rel_tol);

%recovered signal in time domain
xprec=real(Binv*xp);

X_Reconstructed_unscaled(i,:)=xprec';
i

end

X_Reconstructed = X_Reconstructed_unscaled/Scale;

% save Reconstructed_FormationNOCrossing_lhs_2.mat X_Reconstructed
save Reconstructed_FormationNOCrossing_lhs_3.mat X_Reconstructed


% samp = 1;
% Actual = VertAccWork(samp, :);
% Predicted = X_Reconstructed(samp, :);
% figure;
% plot(Actual);
% hold on
% plot(Predicted)

