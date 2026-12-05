function tau = fcn(theta,dtheta,dpsi,v1,v2) %#ok<INUSL>
% PBC_MATLAB_FUNCTION  Body of the "MATLAB Function" block for the
% passivity-based controller (Lab 3, Part II, Exercise 4).
%
% Paste this over the existing block code, or change only the last line of
% the original block (the minimal edit):
%     tau=Gamma_inv*(M*v+C+D+Grav);   -->   tau=Gamma_inv*(v+Grav);
%
% Outer loops deliver  v = -Kp e - Kd de  (torque, with Ki = 0), so
%     Upsilon = g(q) - Kp e - Kd de,   tau = Gamma(theta)^-1 Upsilon,
% and the next blocks take  w_d,i = sign(tau_i) sqrt(|tau_i|).
% Compared with the feedback-linearising law  Gamma^-1 (M v + C + D + g),
% the inertia term M*v and the Coriolis/centrifugal vector C disappear.
% dtheta and dpsi are no longer used; the ports stay so no wiring changes.
% Valid for cos(theta) ~= 0  (|theta| < pi/2), like the original law.

L  = 0.167;
G  = 0.0254;
kF = 2.5526e-5;
kT = 4.2487e-6;

Grav = [0;
        G*sin(theta)];

den = L*L*kF*kF + kT*kT;
Gamma_inv = (1/den)*[-kT, L*kF; L*kF, kT]*[1/cos(theta), 0; 0, 1];

v = [v1(1,1); v2(1,1)];

tau = Gamma_inv*(v + Grav);
