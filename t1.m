clear; clc; close all;

levels_cm = [0 4 8 12]';

% =========================================
% RAW DATA - NEW SESSION
% =========================================

raw1_runs = [
    390540   390074   389807;   % 0 cm
    574371   574153   574123;   % 4 cm
    777115   777549   777858;   % 8 cm
    964320   964433   964461    % 12 cm
];

raw2_runs = [
   -187024   -187278   -187557;   % 0 cm
     35620     35709     35782;   % 4 cm
    281375    281563    281670;   % 8 cm
    517160    517505    517576    % 12 cm
];

% =========================================
% MEAN VALUES
% =========================================

raw1_mean = mean(raw1_runs, 2);
raw2_mean = mean(raw2_runs, 2);

% =========================================
% LINEAR CALIBRATION
% =========================================

p1 = polyfit(raw1_mean, levels_cm, 1);
p2 = polyfit(raw2_mean, levels_cm, 1);

a1 = p1(1);
b1 = p1(2);

a2 = p2(1);
b2 = p2(2);

% =========================================
% ESTIMATED LEVELS
% =========================================

levels1_est = polyval(p1, raw1_mean);
levels2_est = polyval(p2, raw2_mean);

% =========================================
% ERRORS
% =========================================

res1 = levels_cm - levels1_est;
res2 = levels_cm - levels2_est;

RMSE1 = sqrt(mean(res1.^2));
RMSE2 = sqrt(mean(res2.^2));

R2_1 = 1 - sum(res1.^2) / sum((levels_cm - mean(levels_cm)).^2);
R2_2 = 1 - sum(res2.^2) / sum((levels_cm - mean(levels_cm)).^2);

% =========================================
% RESULTS
% =========================================

fprintf('\n=========== FINAL CLEAN CALIBRATION ===========\n');

fprintf('\nSensor 1:\n');
fprintf('h1 = %.12f * raw1 + %.12f\n', a1, b1);
fprintf('R2   = %.6f\n', R2_1);
fprintf('RMSE = %.6f cm\n', RMSE1);

fprintf('\nSensor 2:\n');
fprintf('h2 = %.12f * raw2 + %.12f\n', a2, b2);
fprintf('R2   = %.6f\n', R2_2);
fprintf('RMSE = %.6f cm\n', RMSE2);

fprintf('\n=========== ARDUINO CONSTANTS ===========\n');

fprintf('const double CAL1_A = %.12f;\n', a1);
fprintf('const double CAL1_B = %.12f;\n', b1);

fprintf('const double CAL2_A = %.12f;\n', a2);
fprintf('const double CAL2_B = %.12f;\n', b2);

% =========================================
% PLOTS
% =========================================

figure;

subplot(1,2,1);

plot(raw1_mean, levels_cm, 'bo', 'MarkerSize',10,'LineWidth',2);
hold on;
plot(raw1_mean, levels1_est, 'r','LineWidth',2);

grid on;

xlabel('Raw Sensor 1');
ylabel('Level (cm)');

title('Sensor 1 Calibration');

legend('Measured','Linear Fit');

subplot(1,2,2);

plot(raw2_mean, levels_cm, 'bo', 'MarkerSize',10,'LineWidth',2);
hold on;
plot(raw2_mean, levels2_est, 'r','LineWidth',2);

grid on;

xlabel('Raw Sensor 2');
ylabel('Level (cm)');

title('Sensor 2 Calibration');

legend('Measured','Linear Fit');