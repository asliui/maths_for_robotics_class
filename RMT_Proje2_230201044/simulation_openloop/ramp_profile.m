function w = ramp_profile(t_segment, w_start, w_target, T_acc, T_dec)
% Rampa fonksiyonlu bir hız profili üretir.
% t_segment: zaman vektörü
% w_start: başlangıç hızı
% w_target: plato hızı
% T_acc: hızlanma süresi
% T_dec: yavaşlama süresi

dt = t_segment(2) - t_segment(1);
N = numel(t_segment);

T_total = (t_segment(end) - t_segment(1));
T_const = T_total - T_acc - T_dec;

if T_const < 0
    error("Toplam süre, hızlanma + yavaşlamadan daha kısa olamaz.");
end

w = zeros(1, N);

for i = 1:N
    tau = (i-1)*dt;

    if tau <= T_acc
        w(i) = w_start + (w_target - w_start)*(tau/T_acc);

    elseif tau <= T_acc + T_const
        w(i) = w_target;

    else
        tau_dec = tau - (T_acc + T_const);
        w(i) = w_target + (0 - w_target)*(tau_dec/T_dec);
    end
end
end
