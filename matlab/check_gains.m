% Cross-check of the Python LQR gains (model/gains.py). Requires Control System Toolbox.
% Parameters: hard-coded copy of model/params.py.
% Source: Foerster, "System Identification of the Crazyflie 2.0 Nano Quadrocopter",
% ETH Zurich 2015 (values via https://arxiv.org/pdf/2404.07837 Table II and the thrust
% fit quoted in https://www.github.com/bitcraze/crazyflie-simulation/issues/60;
% geometry from the Bitcraze Crazyflie 2.1 datasheet). See model/params.py for the mapping.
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
% RESULT: NOT YET RUN. MATLAB is unavailable in the build container; this comparison
% must be run on the user's machine and the outcome recorded here.
