% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
clc; clear; close all

t = 0:0.01:200;

load VertDispResp.mat


% Sample = VertAccResp(10000:10005, :)';

Sample = VertDispResp';

x = 0:0.05:50;
v = Sample;
xq = 0:0.01:50;

% figure
% vq1 = interp1(x,v,xq);
% plot(x,v,'o',xq,vq1,':.');
% % xlim([0 2*pi]);
% title('(Default) Linear Interpolation');

% figure
% vq2 = interp1(x,v,xq,'spline');
% plot(x,v,'o',xq,vq2,':.');
% % xlim([0 2*pi]);
% title('Spline Interpolation');

VertDispSplineInterp = interp1(x,v,xq,'spline');

VertDispSplineInterpNew = VertDispSplineInterp';

save VertDispSplineInterpNew.mat VertDispSplineInterpNew