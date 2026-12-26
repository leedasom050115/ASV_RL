function [InitialObservation, LoggedSignals] = asvResetFcn()

% ================= 초기 선박 상태 =================
LoggedSignals.x = -8;
LoggedSignals.y = 0;
LoggedSignals.theta = 0;

% ================= 목표 지점 =================
LoggedSignals.goal = [8, 0];

% ================= 스텝 설정 =================
LoggedSignals.step = 0;
LoggedSignals.maxStep = 300;

% ================= 장애물 정보 =================
LoggedSignals.obs = [-2 3; 1 -2; 3 3; 5 -0.5];
LoggedSignals.obs_r = 0.45;

% ================= 환경 외란 설정 =================
LoggedSignals.current_x = 0.00;
LoggedSignals.current_y = 0.08;

LoggedSignals.wave_amp = 0.05;
LoggedSignals.wave_freq = 0.2;

% ================= 초기 상태 계산 =================
dx = LoggedSignals.goal(1) - LoggedSignals.x;
dy = LoggedSignals.goal(2) - LoggedSignals.y;

distance = sqrt(dx^2 + dy^2);
LoggedSignals.prevDistance = distance;

targetAngle = atan2(dy, dx);

headingError = atan2(sin(targetAngle - LoggedSignals.theta), ...
                     cos(targetAngle - LoggedSignals.theta));

InitialObservation = [
    LoggedSignals.x;
    LoggedSignals.y;
    LoggedSignals.theta;
    distance;
    headingError
];

end