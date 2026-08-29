%% =============================================================
%  RMT Proje 2 - Bölüm A
%  Diferansiyel Sürüş Sembolik Kinematik Modelleri
%  Bu script çalıştırıldığında 2 fonksiyon oluşturur:
%     → forwardKinematics_diffdrive.m
%     → inverseKinematics_diffdrive.m
% =============================================================

clear; clc;

syms r L real                      % fiziksel parametreler
syms phiR_dot phiL_dot real        % tekerlek açısal hızları
syms v w real                      % robotun lineer ve açısal hızları

%% =========================
%  İleri Kinematik (Forward)
%% =========================
% v = r/2 * (phiR + phiL)
% w = r/L * (phiR - phiL)

v_eq = r/2 * (phiR_dot + phiL_dot);
w_eq = r/L * (phiR_dot - phiL_dot);

disp("İleri Kinematik Denklemleri:");
disp(v_eq);
disp(w_eq);

% MATLAB fonksiyonu oluştur
matlabFunction(v_eq, w_eq, ...
    'Vars', [phiR_dot, phiL_dot, r, L], ...
    'File', 'models/forwardKinematics_diffdrive.m');


%% =========================
%  Ters Kinematik (Inverse)
%% =========================
% Çözülecek denklem:
% v = r/2 * (phiR + phiL)
% w = r/L * (phiR - phiL)

[sol_phiR, sol_phiL] = solve(...
    [v == r/2 * (phiR_dot + phiL_dot), ...
     w == r/L * (phiR_dot - phiL_dot)], ...
    [phiR_dot, phiL_dot]);

sol_phiR = simplify(sol_phiR);
sol_phiL = simplify(sol_phiL);

disp("Ters Kinematik Denklemleri:");
disp(sol_phiR);
disp(sol_phiL);

% MATLAB fonksiyonu olarak kaydet
matlabFunction(sol_phiR, sol_phiL, ...
    'Vars', [v, w, r, L], ...
    'File', 'models/inverseKinematics_diffdrive.m');


disp("------------------------------------------------");
disp("İleri ve Ters Kinematik Fonksiyonları Başarıyla Oluşturuldu!");
disp("models/ klasöründe forwardKinematics_diffdrive.m ve inverseKinematics_diffdrive.m dosyalarını görebilirsiniz.");
disp("------------------------------------------------");
