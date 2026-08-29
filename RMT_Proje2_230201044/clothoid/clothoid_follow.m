%% =============================================================
%  RMT Proje 2 – Bölüm C
%  Klotoid (Clothoid) Takibi + Animasyon
% =============================================================

clear; clc; close all;

%% === MODELS klasörünü path'e ekle ===
thisFilePath = mfilename('fullpath');
thisDir = fileparts(thisFilePath);
modelsPath = fullfile(thisDir, '..', 'models');
addpath(modelsPath);

%% === Robot parametreleri ===
r = 0.05;      % tekerlek yarıçapı [m]
L = 0.40;      % tekerlekler arası mesafe [m]

%% === Klotoid parametreleri ===
v = 0.3;        % sabit çizgisel hız [m/s]
a = 0.02;       % curvature slope (kappa = a*s)
T = 50;         % simülasyon süresi
dt = 0.05;      % zaman adımı
t = 0:dt:T;

%% === Başlangıç durumu ===
x = zeros(length(t),1);
y = zeros(length(t),1);
th = zeros(length(t),1);

%% === Kinematik hesap ===
phiR = zeros(length(t),1);
phiL = zeros(length(t),1);

for k = 1:length(t)-1
    
    % kappa(s)
    s = v * t(k);
    kappa = a * s;
    
    % açısal hız
    w = v * kappa;
    
    % ters kinematik
    [phiR(k), phiL(k)] = inverseKinematics_diffdrive(v, w, r, L);
    
    % konum entegre et
    x(k+1) = x(k) + v*cos(th(k)) * dt;
    y(k+1) = y(k) + v*sin(th(k)) * dt;
    th(k+1) = th(k) + w * dt;
end

%% === Grafik 1: Klotoid yolu ===
figure;
plot(x, y, 'k', 'LineWidth', 2);
grid on; axis equal;
xlabel("X [m]");
ylabel("Y [m]");
title("Clothoid Trajectory");

%% === Grafik 2: Tekerlek hızları ===
figure;
plot(t, phiR, 'b', 'LineWidth', 1.5); hold on;
plot(t, phiL, 'r', 'LineWidth', 1.5);
legend("\phi_R", "\phi_L");
xlabel("t [s]");
ylabel("\phi̇ [rad/s]");
title("Wheel Angular Velocities");
grid on;

%% =============================================================
%                  ANİMASYON KISMI
% =============================================================

figure; hold on; grid on;
axis equal;
plot(x, y, 'Color',[0.6 0.6 0.6]);  % yol
xlabel("X [m]"); ylabel("Y [m]");
title("Clothoid Follow – Robot Animasyonu");

for k = 1:5:length(t)
    
    % robot gövdesini çiz (triangle)
    robot_draw(x(k), y(k), th(k));
    
    drawnow;
    pause(0.01);
    
    if k < length(t)
        cla;                      % bir önceki robotu sil
        plot(x, y, 'Color',[0.6 0.6 0.6]);  % tekrar yolu çiz
    end
end
