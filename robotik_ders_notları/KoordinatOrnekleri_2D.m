%% RVC3-MATLAB / Spatial Math Toolbox 2B örnekleri
% Gerekenler: RVC3-MATLAB Toolbox kurulu ve path'te olmalı.
% NOT: Radyan kullanılır.
% UYARI: RVC3'te vektörler SATIR bazlıdır (Nx2 veya Nx3)
clear; clc; close all

% RVC3-MATLAB toolbox'ı yola ekleyelim
rvc3_path = 'C:\Users\burak\OneDrive - Kocaeli Universitesi Uzaktan Egitim Merkezi\RMT-EKIP\RVC3-MATLAB\RVC3-MATLAB\toolbox';
addpath(rvc3_path)
addpath(fullfile(rvc3_path, 'internal'))

%% 0) Temel: SO(2) döndürme, SE(2) öteleme+döndürme, çerçeve çizimi
theta = pi/6;                      % 30°
R = rotm2d(theta);                 % 2x2 dönüş matrisi
T1 = tform2d([1.0, 0.5, theta]);   % SE(2): x=1.0, y=0.5, yaw=30°

figure('Name','Temel Çerçeveler'); axis equal; grid on; hold on
plottform2d(eye(3), 'frame','W');              % Dünya
plottform2d(T1, 'frame','A','color','b');      % A çerçevesi
title('Temel: W ve A çerçeveleri')

%% 1) Bir noktanın dönüştürülmesi (homtrans)
% B çerçevesinde bir nokta -> A -> W
% NOT: RVC3'te noktalar satır vektör olarak (1x2) verilir
pB = [0.4, 0.2];                   % 1x2 nokta (B) - SATIR VEKTÖR
TB_A = tform2d([0.3, -0.1, -pi/8]);% A'dan B'ye
TW_A = T1;                         % W'den A'ya
pA = homtrans(TB_A, pB);           % B -> A
pW = homtrans(TW_A, pA);           % A -> W
plot(pW(1), pW(2), 'ro', 'DisplayName','p_W'); legend show

%% 2) Poligon (ör. kamera görüş dikdörtgeni) dönüştürme zinciri
% C (kamera) -> R (robot) -> W (dünya)
% Kare (C'de): kenar 0.3 m
% NOT: Noktalar Nx2 formatında (her satır bir nokta)
squareC = 0.15*[-1 -1; -1 1; 1 1; 1 -1; -1 -1];  % 5x2
TR_C = tform2d([0.1, 0.0, -pi/2]); % R üzerindeki kamera pozu
TW_R = tform2d([2.0, 1.0, pi/4]);  % W üzerindeki robot pozu
squareW = homtrans(TW_R*TR_C, squareC);

figure('Name','Poligon Zinciri'); axis equal; grid on; hold on
plottform2d(eye(3),'frame','W'); plottform2d(TW_R,'frame','R','color','k');
plottform2d(TW_R*TR_C,'frame','C','color','m');
plot(squareW(:,1), squareW(:,2), 'b-', 'LineWidth',1.5);
title('C -> R -> W zinciri ile poligon dönüşümü')

%% 3) İleri ve geri (inverse) dönüşüm tutarlılık testi
% p_C -> p_W ve sonra geri p_C
pC = [0.2, 0.05];
pW2 = homtrans(TW_R*TR_C, pC);
pC_back = homtrans(inv(TW_R*TR_C), pW2);
err = norm(pC_back - pC);
fprintf('[İleri-geri] ||pC_back - pC|| = %.3g (numerik yuvarlama)\n', err);

%% 4) Kompakt dönüşüm tanımı
% RVC3'te trchain2 fonksiyonu YOK, bunun yerine doğrudan matris çarpımı kullanılır
L1 = 0.8; L2 = 0.6; a = pi/3;
Tchain = tform2d([L1, 0, 0]) * tformr2d(a) * tform2d([L2, 0, 0]);
figure('Name','Bileşik Dönüşüm'); axis equal; grid on; hold on
plottform2d(eye(3),'frame','W'); plottform2d(Tchain,'frame','B','color','g');
title('Bileşik SE(2) dönüşümü')

%% 5) Çizim: çoklu çerçeve dizisi ve nokta bulutu dönüşümü
% R üzerinde 8 yön okları (robot çevresindeki ölçüm ışınlarını temsili)
angles = linspace(-pi, pi, 9); angles(end)=[];
raysR = [0.6*cos(angles)', 0.6*sin(angles)'];  % 8x2 matris (her satır bir nokta)
raysW = homtrans(TW_R, raysR);
figure('Name','Çoklu nokta/ışın dönüşümü'); axis equal; grid on; hold on
plottform2d(eye(3),'frame','W'); plottform2d(TW_R,'frame','R','color','k');
plot(raysW(:,1), raysW(:,2), 'kx'); title('R ışınlarının W''ye taşınması')

%% 6) Kamera merkezinden görülen bir noktanın robot ve dünyaya aktarımı
% C'de (x,y) düzleminde bir tespit noktası:
pC2 = [0.3, 0.0];
pR2 = homtrans(TR_C, pC2);
pW2b = homtrans(TW_R, pR2);
fprintf('C -> R -> W: pW = [%.3f, %.3f]^T\n', pW2b(1), pW2b(2));

%% 7) Animasyon: W->A arasını akıcı göster (animtform2d)
figure('Name','Animasyon'); axis equal; grid on; hold on
plottform2d(eye(3),'frame','W'); plottform2d(T1,'frame','A','color','b');
animtform2d(eye(3), T1, 'fps', 30, 'nsteps', 60, 'axis', [-1 3 -1 3]);

%% 8) Farklı temsil: rotm2d + tformr2d + tform2d ile aynı T
T_alt = tform2d([1.0, 0.5, 0]) * tformr2d(theta);
fprintf('||T1 - T_alt||_F = %.3g (eşdeğerlik)\n', norm(T1 - T_alt,'fro'));

%% 9) Çoklu noktalar (Nx2) toplu dönüşüm, homtrans otomatik yönetir
px = linspace(-0.2,0.2,20); py = 0.1*ones(size(px));
P_C = [px', py'];                % 20x2 (her satır bir nokta)
P_W = homtrans(TW_R*TR_C, P_C);  % toplu dönüşüm
figure('Name','Toplu nokta dönüşümü'); axis equal; grid on; hold on
plot(P_W(:,1), P_W(:,2), '.'); plottform2d(TW_R*TR_C,'frame','C');
title('Nx2 nokta dizisinin toplu dönüştürülmesi')

%% 10) İki dönüşüm arası ara poz alma (lineer interpolasyon)
Tstart = tform2d([0, 0, -pi/3]); Tend = tform2d([2, 1, pi/2]);
N = 20; figure('Name','Ara pozlar'); axis equal; grid on; hold on
plottform2d(Tstart,'frame','S'); plottform2d(Tend,'frame','E');
for k=0:N
    s = k/N;
    % Çeviri ve açı için lineer interpolasyon
    pS = Tstart(1:2,3)'; pE = Tend(1:2,3)';  % Öteleme vektörleri
    thS = atan2(Tstart(2,1), Tstart(1,1));   % Başlangıç açısı
    thE = atan2(Tend(2,1), Tend(1,1));       % Bitiş açısı
    dth = atan2(sin(thE-thS), cos(thE-thS)); % Açı farkı
    Tk = tform2d([(1-s)*pS + s*pE, thS + s*dth]);
    plottform2d(Tk,'color',[.5 .5 .5]);
end
title('Basit SE(2) ara pozlar')

%% 11) Sayısal tutarlılık: inv ve sol-ters kullanımı (nokta üstünden)
pW_test = [1.2, -0.3];
pA_test = homtrans(inv(TW_A), pW_test);   % W -> A
pW_rec  = homtrans(TW_A, pA_test);        % A -> W
fprintf('[inv testi] ||pW_rec - pW|| = %.3g\n', norm(pW_rec - pW_test));

%% 12) Hata kaynakları (yorum):
% - Açı birimleri (radyan/degree karışımı) -> her yerde radyan kullanın.
% - RVC3'te derece için: rotm2d(90, "deg") veya deg2rad(90)
% - Çarpım yönü: p_A = T_AB * p_B (sol çarpım).
% - Noktalar: RVC3'te Nx2 veya Nx3 (her satır bir nokta)
% - homtrans otomatik e2h/h2e yönetir, elle çevirmeyin.
