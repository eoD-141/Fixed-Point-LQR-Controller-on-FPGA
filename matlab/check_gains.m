% Cross-check of the Python LQR gains (model/gains.py). Requires Control System Toolbox.
% Parameters: hard-coded copy of model/params.py.
% Sources (checked 2026-12-11, see model/params.py for quotes and the mapping):
%   m = 27 g: Bitcraze Crazyflie 2.0 datasheet Rev 2, takeoff weight.
%   I = Ixx and the thrust fit: Foerster, "System Identification of the Crazyflie 2.0 Nano
%   Quadrocopter", ETH Zurich 2015, Appendix A (Ixx = 16.571710e-6 kg m^2; 1.66e-5 is rounded).
%   L: arm l = 0.046 m centre of mass to motor axis (Greiff, Lund MSc thesis 2017, eq. 2.9),
%   projected on the roll axis in the X layout.
m = 0.027; I = 1.66e-5; g = 9.81; Ts = 0.001;
L = 0.046*sin(pi/4);
A = zeros(6); A(1,4)=1; A(2,5)=1; A(3,6)=1; A(4,3) = -g;
B = zeros(6,2); B(5,:) = 1/m; B(6,1) = L/I; B(6,2) = -L/I;
xmax = [0.20 0.20 0.35 0.50 0.50 3.0];
umax = [0.10 0.10];
Q = diag(1./xmax.^2); R = diag(1./umax.^2);
sys = c2d(ss(A,B,eye(6),zeros(6,2)), Ts, 'zoh');
K = dlqr(sys.A, sys.B, Q, R);
format long g
disp(K)
% Compare against Python:  python3 -c "from model import params as P, plant, gains; ..."
% Pass criterion: max|K_matlab - K_python| < 1e-6 * max|K_python|.
% RESULT (2026-12-11, MATLAB R2025b Update 4, Control System Toolbox 25.2): PASS.
%   K_matlab = [-0.33498407029821  0.351309732177962  0.377985602554981 -0.209209453091852  0.170974639161812  0.0262891508430932
%                0.334984070298225 0.351309732177976 -0.377985602554991  0.209209453091852  0.170974639161812 -0.0262891508430933]
%   max|K_matlab - K_python| = 5.94e-13, relative 1.57e-12 (criterion < 1e-6).
%   Discretised plant vs Python (formats.default_model): max|dAd| = 8.5e-22, max|dBd| = 2.2e-16.
%   Closed-loop spectral radius max|eig(Ad - Bd*K)| = 0.9974239060 (stable), same as Python.
