% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

load VertAccSplineInterpNew.mat
MainInput = VertAccSplineInterpNew(10001:end, :);

load Reconstructed_FormationNOCrossing_lhs_2_FixedSensor.mat

Comparison = X_Reconstructed;

clearvars VertAccSplineInterpNew X_Reconstructed

AllLocation = 0:0.01:50;

rng(2); 
VehiclePositionIndex = floor(lhsdesign(6,1)*4500+250)';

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

SpatialError_perc = (SpatialError.^2)./(VertDispResp_SpatialNorm.^2)*100; % percentage reconstruction error based on the signal energy
SpatialError_perc(1)=0;
SpatialError_perc(end)=0;

VertDispResp_TemporalNorm = vecnorm(MainInput, 2, 2);
TemporalError = vecnorm(ErrorMat, 2, 2); % it is the root mean square error
% TemporalError_Avg = TemporalError/SpatialPts; % this averaging is not intended

TemporalError_perc = (TemporalError.^2)./(VertDispResp_TemporalNorm.^2)*100;
% TempErr2 = (TemporalError)./(VertDispResp_TemporalNorm)*100

% total reconstruction error of the matrix (remember that this definition
% is different than what we used in the deep leanring project)

% Norm2_Perc = norm(ErrorMat)/norm(MainInput)*100
% NormFro_Perc = norm(ErrorMat, 'fro')/norm(MainInput, 'fro')*100

toc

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





AvgError = mean(SpatialError_perc)


%%


SpatialLocation_leftBegin = SpatialError_perc(1:100);
[MaxVal_Perc, MaxLoc_Perc_pre] = max(SpatialLocation_leftBegin);
MaxLoc_Perc = MaxLoc_Perc_pre;
MaxVal_Perc

NewResultLoc = AllLocation(MaxLoc_Perc)


[MaxVal_Perc_End, MaxLoc_Perc_End] = max(SpatialError_perc);
NewResultLoc_End = AllLocation(MaxLoc_Perc_End)
MaxVal_Perc_End





SpatialError_perc(1) = NaN;
SpatialError_perc(end) = NaN;



figure
subplot(411)
scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
hold on
scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
hold on
plot(AllLocation, SpatialError_perc,  'r', 'linewidth', 2)
set(gca,'xticklabel',{[]})
ylabel('Relative Error (%)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from Left End (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
ylim([0 2])
legend({'Location 1', 'Location 2'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  

SensorLocFromLeftInM = (VehiclePositionIndex-1)/100;

  
  
 
% figure
subplot(412); 
plot([0 50], [0 0], 'Color','b', 'linewidth', 3)
hold on
scatter(SensorLocFromLeftInM, zeros(1, numel(SensorLocFromLeftInM)) , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
hold on
scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
hold on
scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
legend({'Beam', 'Sensor', 'Location 1', 'Location 2'},...
     'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  
 
 
