% -------------------------------------------------------------------------
% Part of the code for: D. Jana, S. Nagarajaiah (2023).
% "Full-Field Vibration Response Estimation from Sparse Multi-Agent Automatic Mobile Sensors Using Formation Control Algorithm"
% Sensors. https://doi.org/10.3390/s23187848
% If you use this code, please cite the paper above. (MIT License)
% -------------------------------------------------------------------------
function [f,P1] = DJ_FFT(disp_BP, fs)

% dt=1/fs;
nF=numel(disp_BP);
% tspan = 0:dt:dt*(nF-1);
% delta_reshape = reshape(delta_BP,w*h,nF);
Y = fft(disp_BP);

P2 = abs(Y/nF);
P1 = P2(1:nF/2+1);
P1(2:end-1) = 2*P1(2:end-1);

f = fs*(0:(nF/2))/nF;

% figure()
% subplot(211)
% plot(tspan,disp_BP);hold on
% 
% subplot(212)
% plot(f,P1);
end

