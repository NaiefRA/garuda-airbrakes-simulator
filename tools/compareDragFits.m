% COMPAREDRAGFITS.M  —  Compare CFD drag points, a cubic fit and the
% CD_lookup_realdata fit (was CD_Fit_1.m)
clc; clear; close all;
addpath(fullfile(fileparts(mfilename('fullpath')), '..'));
setupPaths();

CD_vals = [0.45, 0.44, 0.445, 0.438, 0.439];
M_vals = [0.1, 0.3, 0.4, 0.5, 0.6];
AB_del_val = zeros(1,5);
DATA_1 = readmatrix(projectFile('data', 'CD_lookup_realdata.xlsx'));
M_data_1 = DATA_1(:,1);
CD_data_1 = DATA_1(:,2);

P = polyfit(M_vals, CD_vals, 3);
M_test = linspace(0,2,200);

CD_test = polyval(P,M_test);

figure(); hold on;
plot(M_vals, CD_vals, 'bo-', 'LineWidth',1.2, 'DisplayName', 'CFD points')
plot(M_test, CD_test, 'r-', 'LineWidth', 1.1, 'DisplayName', ' My Fit')
plot(M_data_1(1:70), CD_data_1(1:70), 'k-', 'DisplayName', 'Pravs Fit')
xlabel('Mach Number (M)');
ylabel('Drag Coefficient (C_D)');
title('Drag Coefficient vs Mach Number');
grid on;
legend;