
clear; clc; close all;

%% PARAMETERS
g  = 9.81;

Rm = 7.5;        % terminal resistance [ohm]
kt = 0.0422;     % torque constant [N.m/A]
ke = 0.0422;     % back-EMF constant [V/(rad/s)]

mr = 0.095;      % arm mass [kg]
r  = 0.085;      % arm length Lr [m]

mp = 0.024;      % pendulum mass [kg]
L  = 0.129;      % pendulum length Lp [m]

br = 1e-3;       % arm viscous damping [N.m.s/rad]
bp = 5e-5;       % pendulum viscous damping [N.m.s/rad]


Jr = mr*r^2/12;  % arm inertia 
Jp = mp*L^2/12;  % pendulum inertia 

%% EXPRESSIONS
Jt = Jr + mp*r^2;
Jh = Jp + mp*L^2/4;
c  = 0.5*mp*r*L;
d  = 0.5*mp*g*L;
Dm = br + kt*ke/Rm;
K  = kt/Rm;
Den = Jt*Jh - c^2;    

%% LINEARIZATION AND STATE SPACE
% Upright (alpha = 0), x = [theta; alpha; thetadot; alphadot]
A_up = [0 0 1 0;
    0 0 0 1;
    0  c*d/Den   -Jh*Dm/Den   -c*bp/Den;
    0  d*Jt/Den  -c*Dm/Den    -Jt*bp/Den];
B_up = [0; 0; Jh*K/Den; c*K/Den];

% Hanging (alpha = pi + phi), x = [theta; phi; thetadot; phidot]
A_dn = [0 0 1 0;
    0 0 0 1;
    0   c*d/Den   -Jh*Dm/Den   +c*bp/Den;
    0  -d*Jt/Den  +c*Dm/Den    -Jt*bp/Den];
B_dn = [0; 0; Jh*K/Den; -c*K/Den];

C = [1 0 0 0; 0 1 0 0];
D = [0; 0];

sys_up = ss(A_up, B_up, C, D);
sys_dn = ss(A_dn, B_dn, C, D);

disp('Eigenvalues upright:'); disp(eig(A_up));
disp('Eigenvalues hanging:'); disp(eig(A_dn));

%% CONTROLLER 
Kp_a = 30;   Kd_a = 5;   Ki_a = 0.1;     % alpha loop
Kp_t = 1.5;  Kd_t = 1.5;   Ki_t = 0.05;     % theta loop
N=50;
Kp_min = d*Jt/(c*K);                      % alpha loop needs Kp_a above this

% Check controllability for LQR
Co = ctrb(A_up, B_up);
rank_Co = rank(Co)

% State weighting matrix
Q = diag([10, 1, 2, 1]);

% Control effort weighting
R = 1;

% Calculate optimal feedback gain
K_lqr = lqr(A_up, B_up, Q, R)

% Closed-loop system matrix
A_cl = A_up - B_up*K_lqr;

% Closed-loop poles
poles_lqr = eig(A_cl)
