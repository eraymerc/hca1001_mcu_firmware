%% ========== SAVE SIMULATION DATA ==========
% After FOC+HCA simulation finishes, run below in command window
% immediately to save them in the workspace!

%   Iabc_HCA    = out.Iabc_HCA;
%   Te_HCA_data = out.Te_HCA;
%   rpm_HCA_data = out.rpm_HCA;

% After FOC Only simulation finishes, run below in command window 
% immediately to save them in the workspace!

%   Iabc_FOC    = out.Iabc_FOC;
%   Te_FOC_data = out.Te_FOC;
%   rpm_FOC_data = out.rpm_FOC;

%% ========== FFT ANALYSIS ==========

Fs = 1/pmsm.T_s;
t = Iabc_HCA.time;

% Steady-state window
idx = t >= 1.05 & t <= 1.15;

% Extract Phase A current - 3D array: squeeze to (3 x samples)
values_HCA = squeeze(Iabc_HCA.signals.values);
values_FOC = squeeze(Iabc_FOC.signals.values);

% Phase A is row 1
Ia_HCA = values_HCA(1, idx)';
Ia_FOC = values_FOC(1, idx)';

% Compute FFT
N_HCA = length(Ia_HCA);
N_FOC = length(Ia_FOC);
Y_HCA = abs(fft(Ia_HCA)) / N_HCA;
Y_FOC = abs(fft(Ia_FOC)) / N_FOC;

% Frequency vectors
f_HCA = (0:N_HCA-1) * Fs / N_HCA;
f_FOC = (0:N_FOC-1) * Fs / N_FOC;

% Target harmonic frequencies
f1 = 1 * pmsm.Fe;   % Fundamental = 200 Hz
f5 = 5 * pmsm.Fe;   % 5th harmonic = 1000 Hz
f7 = 7 * pmsm.Fe;   % 7th harmonic = 1400 Hz

% Find nearest frequency as indices
[~, i1_FOC] = min(abs(f_FOC - f1));
[~, i5_FOC] = min(abs(f_FOC - f5));
[~, i7_FOC] = min(abs(f_FOC - f7));
[~, i1_HCA] = min(abs(f_HCA - f1));
[~, i5_HCA] = min(abs(f_HCA - f5));
[~, i7_HCA] = min(abs(f_HCA - f7));

% THD calculation (3rd, 5th, 7th, 9th, 11th, 13th harmonics)
harm_orders = [3, 5, 7, 9, 11, 13];
harm_FOC = zeros(1, length(harm_orders));
harm_HCA = zeros(1, length(harm_orders));

for k = 1:length(harm_orders)
    h = harm_orders(k);
    [~, ih_FOC] = min(abs(f_FOC - h*pmsm.Fe));
    [~, ih_HCA] = min(abs(f_HCA - h*pmsm.Fe));
    harm_FOC(k) = 2*Y_FOC(ih_FOC);
    harm_HCA(k) = 2*Y_HCA(ih_HCA);
end

THD_FOC = 100 * sqrt(sum(harm_FOC.^2)) / (2*Y_FOC(i1_FOC));
THD_HCA = 100 * sqrt(sum(harm_HCA.^2)) / (2*Y_HCA(i1_HCA));

% RESULTS
fprintf('=== Fundamental (%.0f Hz) ===\n', f1);
fprintf('FOC Only : %.4f A\n', 2*Y_FOC(i1_FOC));
fprintf('FOC+HCA  : %.4f A\n\n', 2*Y_HCA(i1_HCA));

fprintf('=== 5th Harmonic (%.0f Hz) ===\n', f5);
fprintf('FOC Only : %.4f A\n', 2*Y_FOC(i5_FOC));
fprintf('FOC+HCA  : %.4f A\n', 2*Y_HCA(i5_HCA));
fprintf(' Reduction: %.1f%%\n\n', (1 - Y_HCA(i5_HCA)/Y_FOC(i5_FOC))*100);

fprintf('=== 7th Harmonic (%.0f Hz) ===\n', f7);
fprintf('FOC Only : %.4f A\n', 2*Y_FOC(i7_FOC));
fprintf('FOC+HCA  : %.4f A\n', 2*Y_HCA(i7_HCA));
fprintf(' Reduction: %.1f%%\n\n', (1 - Y_HCA(i7_HCA)/Y_FOC(i7_FOC))*100);

fprintf('=== Total Harmonic Distortion ===\n');
fprintf('FOC Only : %.2f%%\n', THD_FOC);
fprintf('FOC+HCA  : %.2f%%\n', THD_HCA);
fprintf(' THD Reduction: %.1f%%\n\n', (1 - THD_HCA/THD_FOC)*100);

% PLOT FFT COMPARISON
figure;
plot(f_FOC(1:700), 2*Y_FOC(1:700), 'b', 'LineWidth', 1.2); hold on;
plot(f_HCA(1:700), 2*Y_HCA(1:700), 'r', 'LineWidth', 1.2);
xline(f5, 'k--', '5th');
xline(f7, 'k--', '7th');
xlabel('Frequency (Hz)');
ylabel('Amplitude (A)');
title('Phase Current FFT - FOC Only vs FOC+HCA');
legend('FOC Only', 'FOC+HCA');
grid on;
xlim([0 2000]);

%% ========== TORQUE RIPPLE ANALYSIS ==========

% Use the same steady-state window as the FFT analysis
t_Te = Te_HCA_data.time;
idx_Te = t_Te >= 1.05 & t_Te <= 1.15;

% Extract torque in window (squeeze in case of 3D array)
Te_HCA = squeeze(Te_HCA_data.signals.values);
Te_FOC = squeeze(Te_FOC_data.signals.values);
Te_HCA = Te_HCA(idx_Te);
Te_FOC = Te_FOC(idx_Te);

% Mean torque
mean_Te_HCA = mean(Te_HCA);
mean_Te_FOC = mean(Te_FOC);

% Peak-to-peak ripple
Te_pp_HCA = max(Te_HCA) - min(Te_HCA);
Te_pp_FOC = max(Te_FOC) - min(Te_FOC);

% RMS ripple (std = RMS of AC component)
Te_rms_HCA = std(Te_HCA);
Te_rms_FOC = std(Te_FOC);

% Ripple factor: peak-to-peak based (%)
Te_rf_pp_HCA = Te_pp_HCA / mean_Te_HCA * 100;
Te_rf_pp_FOC = Te_pp_FOC / mean_Te_FOC * 100;

% Ripple factor: RMS based (%)
Te_rf_rms_HCA = Te_rms_HCA / mean_Te_HCA * 100;
Te_rf_rms_FOC = Te_rms_FOC / mean_Te_FOC * 100;

% RESULTS
fprintf('=== Torque Ripple Analysis ===\n');
fprintf('Mean Torque:\n');
fprintf('  FOC Only : %.4f Nm\n', mean_Te_FOC);
fprintf('  FOC+HCA  : %.4f Nm\n\n', mean_Te_HCA);

fprintf('Peak-to-Peak Ripple:\n');
fprintf('  FOC Only : %.4f Nm\n', Te_pp_FOC);
fprintf('  FOC+HCA  : %.4f Nm\n', Te_pp_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - Te_pp_HCA/Te_pp_FOC)*100);

fprintf('RMS Ripple:\n');
fprintf('  FOC Only : %.4f Nm\n', Te_rms_FOC);
fprintf('  FOC+HCA  : %.4f Nm\n', Te_rms_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - Te_rms_HCA/Te_rms_FOC)*100);

% Scales up under no-load as mean torque approaches zero
fprintf('Ripple Factor (Peak-to-Peak based):\n');
fprintf('  FOC Only : %.2f%%\n', Te_rf_pp_FOC); 
fprintf('  FOC+HCA  : %.2f%%\n', Te_rf_pp_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - Te_rf_pp_HCA/Te_rf_pp_FOC)*100);

% Normalized by mean torque as defined in Section 6.1 methodology
fprintf('Ripple Factor (RMS based):\n');
fprintf('  FOC Only : %.2f%%\n', Te_rf_rms_FOC); 
fprintf('  FOC+HCA  : %.2f%%\n', Te_rf_rms_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - Te_rf_rms_HCA/Te_rf_rms_FOC)*100);

% PLOT TORQUE COMPARISON
figure;
plot(t_Te(idx_Te), Te_FOC, 'b', 'LineWidth', 1.2); hold on;
plot(t_Te(idx_Te), Te_HCA, 'r', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('Torque (Nm)');
title('Torque Ripple - FOC Only vs FOC+HCA');
legend('FOC Only', 'FOC+HCA');
grid on;

%% ========== RPM RIPPLE ANALYSIS ==========

% Use the same steady-state window as the other analyses
t_rpm = rpm_HCA_data.time;
idx_rpm = t_rpm >= 1.05 & t_rpm <= 1.15;

% Extract RPM in window (squeeze in case of 3D array)
rpm_HCA = squeeze(rpm_HCA_data.signals.values);
rpm_FOC = squeeze(rpm_FOC_data.signals.values);
rpm_HCA = rpm_HCA(idx_rpm);
rpm_FOC = rpm_FOC(idx_rpm);

% Mean speed
mean_rpm_HCA = mean(rpm_HCA);
mean_rpm_FOC = mean(rpm_FOC);

% Peak-to-peak ripple
rpm_pp_HCA = max(rpm_HCA) - min(rpm_HCA);
rpm_pp_FOC = max(rpm_FOC) - min(rpm_FOC);

% RMS ripple (std = RMS of AC component)
rpm_rms_HCA = std(rpm_HCA);
rpm_rms_FOC = std(rpm_FOC);

% Ripple factor: peak-to-peak based (%)
rpm_rf_pp_HCA = rpm_pp_HCA / mean_rpm_HCA * 100;
rpm_rf_pp_FOC = rpm_pp_FOC / mean_rpm_FOC * 100;

% Ripple factor: RMS based (%)
rpm_rf_rms_HCA = rpm_rms_HCA / mean_rpm_HCA * 100;
rpm_rf_rms_FOC = rpm_rms_FOC / mean_rpm_FOC * 100;

% RESULTS
fprintf('=== RPM Ripple Analysis ===\n');
fprintf('Mean Speed:\n');
fprintf('  FOC Only : %.2f RPM\n', mean_rpm_FOC);
fprintf('  FOC+HCA  : %.2f RPM\n\n', mean_rpm_HCA);

fprintf('Peak-to-Peak Ripple:\n');
fprintf('  FOC Only : %.4f RPM\n', rpm_pp_FOC);
fprintf('  FOC+HCA  : %.4f RPM\n', rpm_pp_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - rpm_pp_HCA/rpm_pp_FOC)*100);

fprintf('RMS Ripple:\n');
fprintf('  FOC Only : %.4f RPM\n', rpm_rms_FOC);
fprintf('  FOC+HCA  : %.4f RPM\n', rpm_rms_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - rpm_rms_HCA/rpm_rms_FOC)*100);

% Normalized by nominal mean speed
fprintf('Ripple Factor (Peak-to-Peak based):\n');
fprintf('  FOC Only : %.4f%%\n', rpm_rf_pp_FOC);
fprintf('  FOC+HCA  : %.4f%%\n', rpm_rf_pp_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - rpm_rf_pp_HCA/rpm_rf_pp_FOC)*100);

% Standard deviation normalized by mean speed
fprintf('Ripple Factor (RMS based):\n');
fprintf('  FOC Only : %.4f%%\n', rpm_rf_rms_FOC);
fprintf('  FOC+HCA  : %.4f%%\n', rpm_rf_rms_HCA);
fprintf('  Reduction: %.1f%%\n\n', (1 - rpm_rf_rms_HCA/rpm_rf_rms_FOC)*100);

% PLOT RPM COMPARISON
figure;
plot(t_rpm(idx_rpm), rpm_FOC, 'b', 'LineWidth', 1.2); hold on;
plot(t_rpm(idx_rpm), rpm_HCA, 'r', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('Speed (RPM)');
title('Speed Ripple - FOC Only vs FOC+HCA');
legend('FOC Only', 'FOC+HCA');
grid on;