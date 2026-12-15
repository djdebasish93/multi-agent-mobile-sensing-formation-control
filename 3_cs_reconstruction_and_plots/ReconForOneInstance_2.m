% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

load VertAccSplineInterpNew.mat

L=50; % total length of the beam is 10 m
Nel=5000; % say the number of elements in the finite element modelling
h=L/Nel;        %length of each element in meter
SpatialFunction=0:h:L;

load D_Interp.mat
Binv = normc(D_Interp);

load VehiclePositionIndex_2.mat

VehiclePositionIndex = VehiclePositionIndex_2;

Instance = 1300;
% Instance = 2580;
% Instance = 2561;
% Instance = 1406;
% Instance = 3746;

q = VehiclePositionIndex(Instance, :);

% SensorNo=10;

% K=SensorNo;
K = size(VehiclePositionIndex, 2); 


T_sense=SpatialFunction(q(1:K));
q_select=[1, q(1:K), Nel+1];

%creating measurement matrix
A=Binv(q_select,:);

Scaling= 10^6; % previously for disp the scaling was 10^8

WorkingWith=VertAccSplineInterpNew(Instance, 1:end)*Scaling;

y=(WorkingWith(q_select))';
Y_sense=WorkingWith( q(1:K));



figure; stem(q_select, y); hold on; plot([0 1001], [0 0]); hold on; plot(WorkingWith)
% figure; plot(WorkingWith)

% lambda=0.08; 

lambda = 0.01;  % in the DL paper
% lambda=0.005; % if lambda is reduced, then it is spitting up more non-zero coefficient ( hence if you are using more no of sensors, try to increase the value of lambda)
% lambda=3; 

rel_tol=0.01;     % study the variation in lambda

tic
[xp, status]=l1_ls(A, y, lambda, rel_tol);
toc

figure
stem(xp); %hold on; plot(x_original)


%recovered signal in time domain
xprec=real(Binv*xp);

figure
plot(WorkingWith);
hold on
plot(xprec)

figure
subplot(2,2,1); plot(SpatialFunction, WorkingWith/Scaling , 'b', 'LineWidth', 2); hold on; scatter(T_sense, Y_sense/Scaling, 100, 'filled' , 'k'); hold on; plot(SpatialFunction, xprec/Scaling ,'--r', 'LineWidth', 2); 
set(gca, 'Box', 'on' , 'TickDir' , 'in' ,'TickLength'  , [.015 .015] , 'XMinorTick' , 'off' ,'YMinorTick', 'off', 'XGrid' , 'on' ,'YGrid', 'on', 'LineWidth' , 2 ); xlim([0 50])
% xlabel('Distance from Left (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman');
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
ylabel('Displacement at 2 sec (m)','fontsize',24,'fontweight','bold','FontName'   , 'Times New Roman');
legend({'Original', 'Random Sampled', 'Reconstructed'},'Location','southeast','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  
title('(a) Reconstruction using random sampling', 'FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')

subplot(222); stem(xp ,'b', 'LineWidth', 1); 
xlim([-1 301])
% xlabel('Basis','fontsize',24,'fontweight','bold','FontName','Times New Roman');
 set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
ylabel('Amplitude','fontsize',24,'fontweight','bold','FontName'   , 'Times New Roman');
 title('(b) Sparse Solution', 'FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')


