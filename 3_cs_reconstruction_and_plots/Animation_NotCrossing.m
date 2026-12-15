% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

load VehiclePositionIndex_2_lhs_3.mat
VehiclePositionIndex = VehiclePositionIndex_2;



 t_All = 0:0.01:100;
 
 VehiclePositionIndexReqd  = VehiclePositionIndex(1:10001,:);
 VehiclePos = (VehiclePositionIndexReqd-1)/100;
 
%   VehicleOrdinate = [0.1 0.1 0.1 0.1 0.1 -0.1 -0.1 -0.1 -0.1 -0.1];
  
  
  
  vehicleNos = 6;
  
  VehicleOrdinate = zeros(1, vehicleNos);
  %%
  
%  figure(100)  
%  for j = 10:10:3000
% clf
%  SensorLocFromLeftInM = VehiclePos(j, :);
%  
% 
% 
%  subplot(4,1,[1 2 3])
% for i = 1:vehicleNos
%     plot(VehiclePos(1:j,i), t_All(1:j), 'linewidth', 2);
%     hold on   
%     scatter(SensorLocFromLeftInM, t_All(j)*ones(1, numel(SensorLocFromLeftInM)) , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
%     hold on
% end
% xlim([0 50])
% ylim([0 31])
% set(gca,'xticklabel',{[]})
% set(gca, 'YDir','reverse')
% ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% % xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
% set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
% set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% %  title('(a) At t=5 s','fontsize',28,'fontweight','bold','FontName','Times New Roman')
% 
% subplot(414); 
% % plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% % hold on
% plot([0 50], [0 0], '--k', 'linewidth', 1)
% hold on
% scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% % hold on
% % scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% % hold on
% % scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
% xlim([0 50]);
% ylim([-0.2 0.2])
% set(gca,'yticklabel',{[]})
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
% set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% % legend({'Mobile Robots'},...
% %      'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  
% 
% 
% M2(j/10) = getframe(gcf) ;
% 
%  end
%  
%  % make movie
% figure
% movie (gcf,M2,1,60)
% Crossing = VideoWriter('Animation_NoCrossing_Video.avi');
% open(Crossing);
% writeVideo(Crossing,M2) ;
% close(Crossing) 
%   
%   
%  return
 
 %% 
  
  
 j = 500;

 SensorLocFromLeftInM = VehiclePos(j, :);
 
figure(1)
 subplot(8,2,[1 3 5])
for i = 1:vehicleNos
    plot(VehiclePos(1:j,i), t_All(1:j), 'linewidth', 2);
    hold on   
    scatter(SensorLocFromLeftInM, t_All(j)*ones(1, numel(SensorLocFromLeftInM)) , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
    hold on
end
xlim([0 50])
ylim([0 31])
set(gca,'xticklabel',{[]})
set(gca, 'YDir','reverse')
ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(a) At t=5 s','fontsize',28,'fontweight','bold','FontName','Times New Roman')

subplot(8,2,7); 
% plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% hold on
plot([0 50], [0 0], '--k', 'linewidth', 1)
hold on
scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% hold on
% scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% hold on
% scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% legend({'Mobile Robots'},...
%      'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  


%%


 j = 1000;

 SensorLocFromLeftInM = VehiclePos(j, :);
 
figure(1)
 subplot(8,2,[2 4 6])
for i = 1:vehicleNos
    plot(VehiclePos(1:j,i), t_All(1:j), 'linewidth', 2);
    hold on   
    scatter(SensorLocFromLeftInM, t_All(j)*ones(1, numel(SensorLocFromLeftInM)) , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
    hold on
end
xlim([0 50])
ylim([0 31])
set(gca,'xticklabel',{[]})
set(gca, 'YDir','reverse')
ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(b) At t=10 s','fontsize',28,'fontweight','bold','FontName','Times New Roman')

subplot(8,2,8); 
% plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% hold on
plot([0 50], [0 0], '--k', 'linewidth', 1)
hold on
scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% hold on
% scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% hold on
% scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% legend({'Mobile Robots'},...
%      'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  


%%


 j = 2000;

 SensorLocFromLeftInM = VehiclePos(j, :);
 
figure(1)
 subplot(8,2,[9 11 13])
for i = 1:vehicleNos
    plot(VehiclePos(1:j,i), t_All(1:j), 'linewidth', 2);
    hold on   
    scatter(SensorLocFromLeftInM, t_All(j)*ones(1, numel(SensorLocFromLeftInM)) , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
    hold on
end
xlim([0 50])
ylim([0 31])
set(gca,'xticklabel',{[]})
set(gca, 'YDir','reverse')
ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(c) At t=20 s','fontsize',28,'fontweight','bold','FontName','Times New Roman')

subplot(8,2,15); 
% plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% hold on
plot([0 50], [0 0], '--k', 'linewidth', 1)
hold on
scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% hold on
% scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% hold on
% scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% legend({'Mobile Robots'},...
%      'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  


%%


 j = 3000;

 SensorLocFromLeftInM = VehiclePos(j, :);
 
figure(1)
 subplot(8,2,[10 12 14])
for i = 1:vehicleNos
    plot(VehiclePos(1:j,i), t_All(1:j), 'linewidth', 2);
    hold on   
    scatter(SensorLocFromLeftInM, t_All(j)*ones(1, numel(SensorLocFromLeftInM)) , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
    hold on
end
xlim([0 50])
ylim([0 31])
set(gca,'xticklabel',{[]})
set(gca, 'YDir','reverse')
ylabel('Time (s)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
% xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [.015 .015] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'off','YGrid', 'off','LineWidth',2);
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'on','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(d) At t=30 s','fontsize',28,'fontweight','bold','FontName','Times New Roman')

subplot(8,2,16); 
% plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% hold on
plot([0 50], [0 0], '--k', 'linewidth', 1)
hold on
scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% hold on
% scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% hold on
% scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
% legend({'Mobile Robots'},...
%      'Location','northeast','Orientation', 'horizontal','FontSize',24,'fontweight','bold','FontName'   , 'Times New Roman')  


 %%

 j = 1;
 SensorLocFromLeftInM = VehiclePos(j, :);
 
 figure(2)
 subplot(8,2,15)
% plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% hold on
plot([0 50], [0 0], '--k', 'linewidth', 1)
hold on
scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% hold on
% scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% hold on
% scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
title('(a)','fontsize',28,'fontweight','bold','FontName','Times New Roman')

j = 618;
 SensorLocFromLeftInM = VehiclePos(j, :);
 
 figure(2)
 subplot(8,2,16)
% plot([0 50], [-0.1 -0.1], '--k', 'linewidth', 1)
% hold on
plot([0 50], [0 0], '--k', 'linewidth', 1)
hold on
scatter(SensorLocFromLeftInM, VehicleOrdinate , 100,'MarkerEdgeColor','k','MarkerFaceColor','r')
% hold on
% scatter(NewResultLoc, zeros(1, numel(NewResultLoc)) , 200, 's', 'MarkerEdgeColor','k','MarkerFaceColor','y')
% hold on
% scatter(NewResultLoc_End, zeros(1, numel(NewResultLoc_End)) , 200, 'd', 'MarkerEdgeColor','k','MarkerFaceColor','g')
xlim([0 50]);
ylim([-0.2 0.2])
set(gca,'yticklabel',{[]})
xlabel('Location from left end (m)','fontsize',24,'fontweight','bold','FontName','Times New Roman')
set(gca, 'Box', 'on', 'TickDir', 'in', 'TickLength', [0 0] , 'XMinorTick'  , 'off', 'YMinorTick', 'off', 'XGrid', 'on','YGrid', 'off','LineWidth',2);
set(gca,'FontSize',24,'fontweight','bold','FontName','Times New Roman','linewidth',1.5)
 title('(b)','fontsize',28,'fontweight','bold','FontName','Times New Roman')
 
 