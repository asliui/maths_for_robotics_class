function robot_draw(x, y, th)

% Robotun boyutu
L = 0.4;

% Üçgen robot şekli
p = [  L/2   0;
      -L/2  L/3;
      -L/2 -L/3 ]';

% Rotasyon matrisi
R = [cos(th) -sin(th); sin(th) cos(th)];

% Rotasyonu uygulacl
p_rot = R * p;

% Çizim
patch(x + p_rot(1,:), y + p_rot(2,:), 'b', 'FaceAlpha', 0.7);

end
