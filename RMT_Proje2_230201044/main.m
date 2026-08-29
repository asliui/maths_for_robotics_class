%% RMT Proje 2 Ana Çalıştırıcı
clear; clc; close all;

disp("=== Bölüm A: Sembolik Modellleme Oluşturuluyor ===");
run("models/diffdrive_symbolic.m");

disp("=== Bölüm B: Açık Çevrim Simülasyonu ===");
run("simulation_openloop/simulate_open_loop.m");

disp("=== Bölüm C: Klotoid Takibi ===");
run("clothoid/clothoid_follow.m");

disp("=== Bölüm D: Dubins ve Reeds-Shepp Yolları ===");
run("dubins_rs/dubins_reeds_shepp.m");

disp("Tüm bölümler tamamlandı!");

