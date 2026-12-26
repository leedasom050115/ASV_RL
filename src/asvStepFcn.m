function [NextObservation, Reward, IsDone, LoggedSignals] = asvStepFcn(Action, LoggedSignals)

% ================= Action 안전 처리 =================
rudder = Action(1);
thrust = Action(2);

if ~isfinite(rudder)
    rudder = 0;
end

if ~isfinite(thrust)
    thrust = 0;
end

rudder = max(min(rudder, 1), -1);
thrust = max(min(thrust, 1), 0);

dt = 0.2;

LoggedSignals.step = LoggedSignals.step + 1;

% ================= 선박 운동 모델 + 환경 외란 =================

% 파랑: 방향 흔들림
wave_yaw = 0.02 * sin(0.2 * LoggedSignals.step);

LoggedSignals.theta = LoggedSignals.theta + rudder * dt + wave_yaw * dt;
LoggedSignals.theta = atan2(sin(LoggedSignals.theta), cos(LoggedSignals.theta));

% 조류: 한 방향으로 밀림
current_x = 0.00;
current_y = 0.02;

LoggedSignals.x = LoggedSignals.x + ...
    (thrust * cos(LoggedSignals.theta) + current_x) * dt;

LoggedSignals.y = LoggedSignals.y + ...
    (thrust * sin(LoggedSignals.theta) + current_y) * dt;

% ================= 상태 계산 =================
goal = LoggedSignals.goal;

dx = goal(1) - LoggedSignals.x;
dy = goal(2) - LoggedSignals.y;

distance = sqrt(dx^2 + dy^2);
targetAngle = atan2(dy, dx);

headingError = atan2(sin(targetAngle - LoggedSignals.theta), ...
                     cos(targetAngle - LoggedSignals.theta));

NextObservation = [
    LoggedSignals.x;
    LoggedSignals.y;
    LoggedSignals.theta;
    distance;
    headingError
];

% ================= 보상 함수 =================
prevDistance = LoggedSignals.prevDistance;

% 목표에 가까워지면 +, 멀어지면 -
Reward = prevDistance - distance;

% 방향이 목표와 많이 다르면 감점
Reward = Reward - 0.02 * abs(headingError);

% 시간 패널티
Reward = Reward - 0.01;
IsDone = false;

% ================= 장애물 충돌 패널티 =================
% obs = LoggedSignals.obs;
% obs_r = LoggedSignals.obs_r;

% IsDone = false;

% for i = 1:size(obs,1)
    % d_obs = sqrt((LoggedSignals.x - obs(i,1))^2 + ...
                 % (LoggedSignals.y - obs(i,2))^2);
% 
    % if d_obs < obs_r + 0.4
        % Reward = Reward - 100;
        % IsDone = true;
        % return;
    % end
% end

% 현재 거리 저장
LoggedSignals.prevDistance = distance;

% ================= 종료 조건 =================

% 도킹 성공
if distance < 0.3
    Reward = Reward + 100;
    IsDone = true;
end

% 영역 이탈
if abs(LoggedSignals.x) > 10 || abs(LoggedSignals.y) > 10
    Reward = Reward - 100;
    IsDone = true;
end

% 최대 스텝 초과
if LoggedSignals.step >= LoggedSignals.maxStep
    IsDone = true;
end

% Reward 안전 처리
if ~isfinite(Reward)
    Reward = -100;
    IsDone = true;
end

end