%% Motor parameters (used by both models)
clear;
J  = 0.01;     % kg m^2
KT = 0.2;      % N m/A
Ke = 0.2;      % V s/rad
Ra = 2.0;      % Ohm
La = 0.05;     % H
d1 = 0.01;     % N m s/rad
d2 = 0.005;    % N m s^2/rad^2

%% Exercise 1b: u = A sin(w t), x(0) = 0
% frequencies tested: 0.1 0.3 1 3 5 8 10 12 15 30 100 300
x0   = [0; 0; 0];          % initial state 
A    = 0.01;               % small amplitude [V]
w    = 10;                 % frequency 
T    = max(100, 50*2*pi/w);    % long horizon, at least 50 periods [s]
hmax = 2*pi/w/20;              % max step: at least 20 points per period [s]

%% Exercise 1c: closed loop u = -k*ia, x(0) = (0, 20, 0)
x0   = [0; 20; 0];
k1   = 1;
k2   = 10;
T    = 10;
hmax = 1e-3;