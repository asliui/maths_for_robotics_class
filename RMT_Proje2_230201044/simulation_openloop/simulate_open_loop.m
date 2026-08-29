%% =============================================================
%  RMT Proje 2 - Bölüm B
%  Açık Çevrim Diferansiyel Sürüş Simülasyonu (120 saniye)
% =============================================================

clear; clc; close all;

% Robot parametreleri (URDF'ten almanız gerekir)
r = 0.05;   % tekerlek yarıçapı [m]
L = 0.40;   % tekerlekler arası mesafe [m]

dt = 0.05;
T_total = 120;

%% === Zaman segmentlerini tanımlayalım ===
t1 = 0:dt:40;          % doğrusal hareket
t2 = 40+dt:dt:80;      % olduğu yerde dönme
t3 = 80+dt:dt:120;     % yay çizerek dönme

%% === 1) Doğrusal hareket: phiR = phiL ===
w_lin = 2; % rad/s
phiR_seg1 = ramp_profile(t1, 0, w_lin, 5, 5);
phiL_seg1 = ramp_profile(t1, 0, w_lin, 5, 5);

%% === 2) Olduğu yerde dönme: phiR = -phiL ===
w_turn = 1.5;
phiR_seg2 = ramp_profile(t2, 0,  w_turn, 5, 5);
phiL_seg2 = ramp_profile(t2, 0, -w_turn, 5, 5);

%% === 3) Yay çizerek dönme: phiR > phiL ===
w_outer = 2.0;
w_inner = 1.0;
phiR_seg3 = ramp_profile(t3, 0, w_outer, 5, 5);
phiL_seg3 = ramp_profile(t3, 0, w_inner, 5, 5);

%% === Tek bir zaman ekseni ve hız vektörü oluştur ===
t  = [t1, t2, t3];
phiR = [phiR_seg1, phiR_seg2, phiR_seg3];
phiL = [phiL_seg1, phiL_seg2, phiL_seg3];

N = numel(t);

%% === Durum değişkenleri ===
x = zeros(1, N);
y = zeros(1, N);
th = zeros(1, N);

for k = 1:N-1
    % ileri kinematik → robot hızları
    [v, w] = forwardKinematics_diffdrive(phiR(k), phiL(k), r, L);
    
    % Euler integrasyonu
    x(k+1)  = x(k)  + v*cos(th(k))*dt;
    y(k+1)  = y(k)  + v*sin(th(k))*dt;
    th(k+1) = th(k) + w*dt;
end

%% ========= Grafikler =========

% 1) X-Y Yol Grafiği
figure;
plot(x, y, 'LineWidth', 2);
title("Robot Trajectory (Open Loop)");
xlabel("X [m]"); ylabel("Y [m]");
axis equal; grid on;

% 2) Tekerlek hızları
figure;
plot(t, phiR, 'LineWidth', 1.5); hold on;
plot(t, phiL, 'LineWidth', 1.5);
title("Wheel Angular Velocities");
xlabel("t [s]"); ylabel("\omega [rad/s]");
legend("\phi_R dot", "\phi_L dot");
grid on;

% 3) Tekerlek ivmeleri
alphaR = [diff(phiR)/dt, 0];
alphaL = [diff(phiL)/dt, 0];

figure;
plot(t, alphaR, 'LineWidth', 1.2); hold on;
plot(t, alphaL, 'LineWidth', 1.2);
title("Wheel Angular Accelerations");
xlabel("t [s]"); ylabel("\alpha [rad/s^2]");
legend("\alpha_R", "\alpha_L");
grid on;

disp("Bölüm B başarıyla tamamlandı!");
