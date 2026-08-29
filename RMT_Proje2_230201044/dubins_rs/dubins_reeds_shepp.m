%% =============================================================
%  RMT Proje 2 - Bölüm D
%  Dubins ve Reeds–Shepp Yörünge Planlama + Tekerlek Hız Profilleri
% =============================================================

clear; clc; close all;

%% === MODELS klasörünü path'e ekle ===
thisFilePath = mfilename('fullpath');
thisDir      = fileparts(thisFilePath);
modelsPath   = fullfile(thisDir, '..', 'models');
addpath(modelsPath);

%% === Robot parametreleri ===
r = 0.05;    % tekerlek yarıçapı
L = 0.40;    % tekerlekler arası mesafe
Rmin = 1.0;  % minimum dönüş yarıçapı

%% === Dubins ve Reeds-Shepp bağlantıları ===
dubConn = dubinsConnection('MinTurningRadius', Rmin);
rsConn  = reedsSheppConnection('MinTurningRadius', Rmin);

startPose = [0 0 0];
goalPose  = [10 5 pi];

[pathDubins, ~] = connect(dubConn, startPose, goalPose);
[pathRS, ~]     = connect(rsConn,  startPose, goalPose);

pd = pathDubins{1};
pr = pathRS{1};

%% === Yolları örnekleyelim ===
step = 0.1;

sD = 0:step:pd.Length;
posesD = interpolate(pd, sD);

sR = 0:step:pr.Length;
posesR = interpolate(pr, sR);

x_d = posesD(:,1); y_d = posesD(:,2); th_d = posesD(:,3);
x_r = posesR(:,1); y_r = posesR(:,2); th_r = posesR(:,3);

%% === GRAFİK 1 : Dubins vs Reeds-Shepp ===
figure;
plot(x_d, y_d,'b-','LineWidth',2); hold on;
plot(x_r, y_r,'r--','LineWidth',2);
plot(startPose(1), startPose(2),'go','MarkerSize',8,'LineWidth',2);
plot(goalPose(1),  goalPose(2),'rx','MarkerSize',8,'LineWidth',2);
legend('Dubins','Reeds-Shepp','Start','Goal');
xlabel("X [m]"); ylabel("Y [m]");
title("Dubins vs Reeds-Shepp Paths");
axis equal; grid on;

%% ==================== Bölüm D – Tekerlek Hız Profilleri ====================

v_des = 0.5;      % sabit çizgisel hız
numSamples = 500;
sVals = linspace(0, pd.Length, numSamples);

poses = interpolate(pd, sVals);
x_d = poses(:,1); y_d = poses(:,2); th_d = poses(:,3);

dt = (pd.Length / v_des) / numSamples;
t = (0:numSamples-1)' * dt;

v_vec  = v_des * ones(numSamples-1,1);
w_vec  = zeros(numSamples-1,1);
phiR   = zeros(numSamples-1,1);
phiL   = zeros(numSamples-1,1);

for k = 1:numSamples-1
    dtheta = wrapToPi_local(th_d(k+1) - th_d(k));
    w_vec(k) = dtheta / dt;

    % Ters kinematik
    [phiR(k), phiL(k)] = inverseKinematics_diffdrive(v_vec(k), w_vec(k), r, L);
end

%% === GRAFİK 2 - Çizgisel ve Açısal Hızlar ===
figure;
subplot(2,1,1)
plot(t(1:end-1), v_vec,'LineWidth',2); grid on;
ylabel("v [m/s]"); title("Linear Velocity v(t)");

subplot(2,1,2)
plot(t(1:end-1), w_vec,'LineWidth',2); grid on;
ylabel("w [rad/s]"); xlabel("t [s]");
title("Angular Velocity w(t)");

%% === GRAFİK 3 - Tekerlek Açısal Hızları ===
figure;
plot(t(1:end-1), phiR,'b','LineWidth',2); hold on;
plot(t(1:end-1), phiL,'r','LineWidth',2);
legend("\phi_R dot","\phi_L dot");
xlabel("t [s]"); ylabel("ω [rad/s]");
title("Wheel Angular Velocities"); grid on;

%% === Lokal wrap fonksiyonu ===
function ang = wrapToPi_local(ang)
    ang = mod(ang + pi, 2*pi) - pi;
end
