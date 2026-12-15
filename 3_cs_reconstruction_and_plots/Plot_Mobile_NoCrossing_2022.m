% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

load VertAccSplineInterpNew.mat
MainInput = VertAccSplineInterpNew(10001:end, :);

load Reconstructed_FormationNOCrossing_lhs_3.mat

Comparison = X_Reconstructed;

clearvars VertAccSplineInterpNew X_Reconstructed

AllLocation = 0:0.01:50;


%% Error Calculation (row axis indicates time and column axis indicates space)

Duration = 100; % in seconds
dt = 0.01;
TimeSeries = (0:dt:Duration);

ErrorMat = MainInput-Comparison;

TemporalPts = size(ErrorMat, 1);   
SpatialPts = size(ErrorMat, 2);

VertDispResp_SpatialNorm = vecnorm(MainInput, 2, 1);


% first checking at which spatial points the error is worst

SpatialError = vecnorm(ErrorMat, 2, 1);  % it is the root mean square error
% SpatialError_Avg = SpatialError/TemporalPts;  % this averaging is not intended

% [MaxVal, MaxLoc] = max(SpatialError_Avg);

SpatialError_perc = (SpatialError.^2)./mean(VertDispResp_SpatialNorm.^2)*100; % percentage reconstruction error based on the signal energy
SpatialError_perc(1)=0;
SpatialError_perc(end)=0;

VertDispResp_TemporalNorm = vecnorm(MainInput, 2, 2);
TemporalError = vecnorm(ErrorMat, 2, 2); % it is the root mean square error
TemporalError_Avg = TemporalError/SpatialPts; % this averaging is not intended

TemporalError_perc = (TemporalError.^2)./(VertDispResp_TemporalNorm.^2)*100;


% TempErr2 = (TemporalError)./(VertDispResp_TemporalNorm)*100

% total reconstruction error of the matrix (remember that this definition
% is different than what we used in the deep leanring project)

% Norm2_Perc = norm(ErrorMat)/norm(MainInput)*100
% NormFro_Perc = norm(ErrorMat, 'fro')/norm(MainInput, 'fro')*100

% toc

figure;
subplot(211); plot(AllLocation, SpatialError_perc);
subplot(212); plot(TimeSeries, TemporalError_perc);

% timeIns = 3746;
% timeIns = 2562;
% timeIns = 1406;
timeIns = 8050;
figure; subplot(211);
plot(AllLocation, MainInput(timeIns, :));
hold on; plot(AllLocation, Comparison(timeIns, :));



Norm2_Perc = norm(ErrorMat)/norm(MainInput)*100
NormFro_Perc = norm(ErrorMat, 'fro')/norm(MainInput, 'fro')*100
AvgError = mean(SpatialError_perc)

%%

load VehiclePositionIndex_2_lhs_3.mat
VehiclePositionIndex = VehiclePositionIndex_2;


%%


SpatialLocation10to40 = SpatialError_perc(1001:4000);
[MaxVal_Perc, MaxLoc_Perc_pre] = max(SpatialLocation10to40);
MaxLoc_Perc = MaxLoc_Perc_pre+1000;
MaxVal_Perc

NewResultLoc = AllLocation(MaxLoc_Perc)


[MaxVal_Perc_End, MaxLoc_Perc_End] = max(SpatialError_perc);
NewResultLoc_End = AllLocation(MaxLoc_Perc_End)
MaxVal_Perc_End





SpatialError_perc(1) = NaN;
SpatialError_perc(end) = NaN;



 
 t_All = 0:0.01:100;
 
 VehiclePositionIndexReqd  = VehiclePositionIndex(1:10001,:);
 VehiclePos = (VehiclePositionIndexReqd-1)/100;
 
figure
 subplot(5,1,[1 2 3 4])
for i = 1:6
    plot(VehiclePos(:,i), t_All, 'linewidth', 2);
    hold on   
end
xlim([0 50])
set(gca,'xticklabel',{[]})
set(gca, 'YDir','reverse')
ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(a) Sparse entries of the spatio-temporal matrix','fontsize',28,'fontweight','bold','FontName','Times New Roman')
 
 subplot(515)
scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
hold on
scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
hold on
plot(AllLocation, SpatialError_perc,  'r', 'linewidth', 2)
% set(gca,'xticklabel',{[]})
ylabel('Relative Error (%)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
xlabel('Location from Left End (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
ylim([0 3])
legend({'Location 1', 'Location 2'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  
 title('(b) Relative Error (%) in space','fontsize',28,'fontweight','bold','FontName','Times New Roman')
 
 
 
 
 
 
 
 
 
 
figure
subplot(411);
plot(TimeSeries, MainInput(:,MaxLoc_Perc), 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc), '--r', 'linewidth', 2);
ylabel('Acceleration (m/s^2) at Location 1','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca,'xticklabel',{[]})
xlim([50 55])
% ylim([-4 4])
% xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
legend({'Actual', 'Reconstructed'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  
 
subplot(412);
plot(TimeSeries, MainInput(:,MaxLoc_Perc_End)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc_End)*10^3, '--r', 'linewidth', 2);
ylabel('Acceleration (mm/s^2) at Location 2','fontsize',24,'fontweight','bold','FontName','Times New Roman')
xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
xlim([50 55])


%% figures for 2023 sensors paper



 
figure(11)
set(0,'defaulttextinterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex'); 
 subplot(5,1,[1 2 3 4])
for i = 1:6
    plot(VehiclePos(:,i), t_All, 'linewidth', 2);
    hold on   
end
xlim([0 50])
set(gca,'xticklabel',{[]})
set(gca, 'YDir','reverse')
ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(a) Sparse entries of the spatio-temporal matrix','fontsize',28,'fontweight','bold','FontName','Times New Roman')
 
 subplot(515)
scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
hold on
scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
hold on
plot(AllLocation, SpatialError_perc,  'r', 'linewidth', 2)
% set(gca,'xticklabel',{[]})
ylabel('Relative Error (\%)','fontsize',24, 'interpreter', 'latex')
xlabel('Location from Left End (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
ylim([0 2])
legend({'Location 1', 'Location 2'},...
     'Location','northwest','Orientation', 'horizontal','FontSize',24, 'interpreter', 'latex')  
 title('(b) Relative Error (\%) in space','fontsize',28, 'interpreter', 'latex')
 
 






figure(12)
set(0,'defaulttextinterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex'); 
subplot(411);
plot(TimeSeries, MainInput(:,MaxLoc_Perc), 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc), '--r', 'linewidth', 2);
ylabel('(a) Acceleration (m/s$^2$) at Location 1','fontsize',24)
set(gca,'xticklabel',{[]})
xlim([50 55])
ylim([-0.01 0.01])
yticks([-0.01, 0, 0.01])
yticklabels({'$-0.01$', '$0$', '$0.01$'})
% xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'linewidth',1.5)
legend({'Actual', 'Reconstructed'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24, 'interpreter', 'latex')  
 
subplot(412);
plot(TimeSeries, MainInput(:,MaxLoc_Perc_End)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc_End)*10^3, '--r', 'linewidth', 2);
ylabel('(b) Acceleration (mm/s$^2$) at Location 2','fontsize',24,'fontweight','bold','FontName','Times New Roman')
xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
xlim([50 55])
ylim([-10 10])
yticks([-10, 0, 10])
yticklabels({'$-10$', '$0$', '$10$'})



close all
figure(14)
set(0,'defaulttextinterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex'); 
subplot(411);
plot(TimeSeries, MainInput(:,MaxLoc_Perc)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc)*10^3, '--r', 'linewidth', 2);
ylabel('(a) Acceleration (mm/s$^2$) at Location 1','fontsize',24)
set(gca,'xticklabel',{[]})
xlim([50 55])
ylim([-10 10])
yticks([-10, 0, 10])
yticklabels({'$-10$', '$0$', '$10$'})
% xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'linewidth',1.5)
legend({'Actual', 'Reconstructed'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24, 'interpreter', 'latex')  
 
subplot(412);
plot(TimeSeries, MainInput(:,MaxLoc_Perc_End)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc_End)*10^3, '--r', 'linewidth', 2);
ylabel('(b) Acceleration (mm/s$^2$) at Location 2','fontsize',24,'fontweight','bold','FontName','Times New Roman')
xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
xlim([50 55])
ylim([-10 10])
yticks([-10, 0, 10])
yticklabels({'$-10$', '$0$', '$10$'})




figure(15)
set(0,'defaulttextinterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex'); 
subplot(4,2,[1 2]);
plot(TimeSeries, MainInput(:,MaxLoc_Perc)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc)*10^3, '--r', 'linewidth', 2);
ylabel('(a) Acceleration (mm/s$^2$) at Location 1','fontsize',24)
set(gca,'xticklabel',{[]})
xlim([50 55])
ylim([-10 10])
yticks([-10, 0, 10])
yticklabels({'$-10$', '$0$', '$10$'})

% xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'linewidth',1.5)
legend({'Actual', 'Reconstructed'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24, 'interpreter', 'latex')  
 
subplot(4, 2, [3 4]);
plot(TimeSeries, MainInput(:,MaxLoc_Perc_End)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries, Comparison(:,MaxLoc_Perc_End)*10^3, '--r', 'linewidth', 2);
ylabel('(b) Acceleration (mm/s$^2$) at Location 2','fontsize',24,'fontweight','bold','FontName','Times New Roman')
xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
xlim([50 55])
ylim([-10 10])
yticks([-10, 0, 10])
yticklabels({'$-10$', '$0$', '$10$'})


% % close all
% figure(14)
% set(0,'defaulttextinterpreter','latex')
% set(groot,'defaultAxesTickLabelInterpreter','latex'); 
subplot(4,2,[5 7]);
plot(TimeSeries(5471:5500), MainInput(5471:5500,MaxLoc_Perc)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries(5471:5500), Comparison(5471:5500,MaxLoc_Perc)*10^3, '--r', 'linewidth', 2);
ylabel('(c) Acceleration (mm/s$^2$) at Location 1','fontsize',24)
% set(gca,'xticklabel',{[]})
% xlim([50 55])
% ylim([-0.01 0.01])
% yticks([-0.01, 0, 0.01])
% yticklabels({'$-0.01$', '$0$', '$0.01$'})
xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'linewidth',1.5)
% legend({'Actual', 'Reconstructed'},...
%      'Location','northeast','Orientation', 'horizontal','FontSize',24, 'interpreter', 'latex')  
 
subplot(4, 2,[6 8]);
plot(TimeSeries(5471:5500), MainInput(5471:5500,MaxLoc_Perc_End)*10^3, 'b', 'linewidth', 3);
hold on
plot(TimeSeries(5471:5500), Comparison(5471:5500,MaxLoc_Perc_End)*10^3, '--r', 'linewidth', 2);
ylabel('(d) Acceleration (mm/s$^2$) at Location 2','fontsize',24,'fontweight','bold','FontName','Times New Roman')
xlabel('Time (sec)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.005 .005] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% xlim([50 55])
% ylim([-10 10])
% yticks([-10, 0, 10])
% yticklabels({'$-10$', '$0$', '$10$'})
