clc;
clear;
close all;

% =========================================================
% REAL-TIME HYBRID FUZZY CONTROLLER
% LIVE PLOTTING + PERFORMANCE ANALYSIS
% =========================================================

% =========================
% SERIAL SETTINGS
% =========================
port = 'COM4';
baud = 115200;

% =========================
% RESET SERIAL
% =========================
instrreset;

old = instrfind;

if ~isempty(old)

    fclose(old);
    delete(old);

end

% =========================
% OPEN SERIAL
% =========================
s = serial(port,'BaudRate',baud);

s.Timeout = 5;
s.Terminator = 'LF';
s.InputBufferSize = 1000000;

try

    fopen(s);

catch

    instrreset;
    pause(2);

    fopen(s);

end

pause(3);

disp('==========================================');
disp('REAL-TIME HYBRID FUZZY LOGGER');
disp('==========================================');

% =========================
% CLEAR BUFFER
% =========================
while s.BytesAvailable > 0

    fgetl(s);

end

% =========================
% START TEST
% =========================
fprintf(s,'r');

disp('Command sent: r');
disp('Waiting for FUZZY_CONTROL_BEGIN...');
disp(' ');

data = [];

% =========================================================
% LIVE PLOT WINDOW
% =========================================================
figure('Name','REAL-TIME FUZZY CONTROL','NumberTitle','off');

% =========================
% H2 RESPONSE
% =========================
subplot(2,1,1);

h_h2 = animatedline( ...
    'Color','b', ...
    'LineWidth',2);

h_ref = animatedline( ...
    'Color','r', ...
    'LineStyle','--', ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('h2 (cm)');

title('Real-Time Hybrid Incremental Fuzzy Control');

legend('h2','Reference');

% =========================
% PWM
% =========================
subplot(2,1,2);

h_pwm = animatedline( ...
    'Color','k', ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('PWM');

title('Control Signal');

drawnow;

% =========================================================
% MAIN LOOP
% =========================================================
while true

    try

        line = fgetl(s);

    catch

        disp('Waiting for Arduino...');
        continue;

    end

    line = strtrim(line);

    if isempty(line)
        continue;
    end

    disp(line);

    % =====================================
    % FILLING MODE MESSAGE
    % =====================================
    if strcmp(line,'FILLING_MODE')

        disp('Auto filling started...');
        continue;

    end

    % =====================================
    % FUZZY CONTROL START
    % =====================================
    if strcmp(line,'FUZZY_CONTROL_BEGIN')

        disp('Fuzzy control started...');
        continue;

    end

    % =====================================
    % TEST COMPLETE
    % =====================================
    if strcmp(line,'TEST_COMPLETE')

        disp(' ');
        disp('Test completed.');

        break;

    end

    % =====================================
    % CSV DATA
    % =====================================
    values = sscanf( ...
        line, ...
        '%f,%f,%f,%f,%f,%f,%f')';

    % Expected:
    % t,h1,h2,e,de,dpwm,pwm

    if length(values) == 7

        data = [data; values]; %#ok<AGROW>

        % =====================================
        % LIVE UPDATE
        % =====================================
        t_live = values(1)/1000;

        h2_live = values(3);

        pwm_live = values(7);

        addpoints(h_h2, ...
            t_live, ...
            h2_live);

        addpoints(h_ref, ...
            t_live, ...
            10);

        addpoints(h_pwm, ...
            t_live, ...
            pwm_live);

        drawnow limitrate;

    end
end

% =========================================================
% STOP SYSTEM
% =========================================================
fprintf(s,'e');

pause(0.5);

fclose(s);
delete(s);

clear s;

disp(' ');
disp('Serial closed.');

% =========================================================
% CHECK DATA
% =========================================================
if isempty(data)

    error('No numeric data received.');

end

% =========================================================
% EXTRACT DATA
% =========================================================
t_ms = data(:,1);

h1 = data(:,2);
h2 = data(:,3);

err = data(:,4);

de = data(:,5);

dpwm = data(:,6);

pwm = data(:,7);

t = t_ms / 1000;

ref = 10 * ones(size(t));

% =========================================================
% PERFORMANCE INDICES
% =========================================================

% =========================
% RMSE
% =========================
RMSE = sqrt(mean(err.^2));

% =========================
% MAE
% =========================
MAE = mean(abs(err));

% =========================
% STEADY STATE ERROR
% =========================
N = min(20,length(err));

Ess = mean(abs(err(end-N+1:end)));

% =========================
% OVERSHOOT
% =========================
max_h2 = max(h2);

Overshoot = ...
    ((max_h2 - ref(1)) / ref(1)) * 100;

if Overshoot < 0

    Overshoot = 0;

end

% =========================
% PWM
% =========================
meanPWM = mean(pwm);

maxPWM = max(pwm);

minPWM = min(pwm);

% =========================================================
% SETTLING TIME ±2%
% =========================================================
band = 0.02 * ref(1);

Ts = NaN;

for k = 1:length(err)

    if all(abs(err(k:end)) <= band)

        Ts = t(k);

        break;

    end
end

% =========================================================
% RISE TIME
% =========================================================
h0 = h2(1);
hf = ref(1);

h10 = h0 + 0.1*(hf-h0);
h90 = h0 + 0.9*(hf-h0);

i10 = find(h2 >= h10,1);
i90 = find(h2 >= h90,1);

if isempty(i10) || isempty(i90)

    Tr = NaN;

else

    Tr = t(i90) - t(i10);

end

% =========================================================
% PRINT RESULTS
% =========================================================
fprintf('\n');

fprintf('==========================================\n');
fprintf('HYBRID FUZZY PERFORMANCE RESULTS\n');
fprintf('==========================================\n');

fprintf('RMSE               = %.4f cm\n',RMSE);

fprintf('MAE                = %.4f cm\n',MAE);

fprintf('Steady-State Error = %.4f cm\n',Ess);

fprintf('Overshoot          = %.3f %%\n',Overshoot);

fprintf('Rise Time          = %.3f s\n',Tr);

fprintf('Settling Time      = %.3f s\n',Ts);

fprintf('Mean PWM           = %.2f\n',meanPWM);

fprintf('Max PWM            = %.2f\n',maxPWM);

fprintf('Min PWM            = %.2f\n',minPWM);

fprintf('==========================================\n');

% =========================================================
% ±2% BAND
% =========================================================
upperBand = ref + 0.02*ref;
lowerBand = ref - 0.02*ref;

% =========================================================
% FINAL PLOT - H2
% =========================================================
figure;

plot(t,h2, ...
    'b', ...
    'LineWidth',2);

hold on;

plot(t,ref, ...
    'r--', ...
    'LineWidth',2);

plot(t,upperBand, ...
    'g:', ...
    'LineWidth',1.5);

plot(t,lowerBand, ...
    'g:', ...
    'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('h2 (cm)');

title('Real-Time Hybrid Incremental Fuzzy Control');

legend('h2','Reference','+2%','-2%');

% =========================================================
% H1
% =========================================================
figure;

plot(t,h1, ...
    'k', ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('h1 (cm)');

title('Tank 1 Level');

% =========================================================
% ERROR
% =========================================================
figure;

plot(t,err, ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('Error (cm)');

title('Tracking Error');

% =========================================================
% PWM
% =========================================================
figure;

plot(t,pwm, ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('PWM');

title('Control Signal');

% =========================================================
% DELTA ERROR
% =========================================================
figure;

plot(t,de, ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('de');

title('Delta Error');

% =========================================================
% DELTA PWM
% =========================================================
figure;

plot(t,dpwm, ...
    'LineWidth',2);

grid on;

xlabel('Time (s)');
ylabel('dPWM');

title('Fuzzy Output Correction');