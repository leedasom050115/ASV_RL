clc; close all;

set(0,'DefaultFigureVisible','on');

% ================= 학습된 Agent 불러오기 =================
agent = agent1_Trained_3;

% ================= 기본 설정 =================
x = -8;
y = 0;
theta = 0;

goal = [8, 0];

red_marker = [6, 2];
blue_marker = [6, -2];
green_marker = goal;

obs = [-2 3; 1 -2; 3 3; 5 -0.5];
obs_r = 0.45;

T = 250;
path_x = zeros(1,T);
path_y = zeros(1,T);
distance_history = zeros(1,T);
reward_history = zeros(1,T);
wave_history = zeros(1,T);

% ================= 환경 외란 설정 =================
current_x = 0.00;
current_y = 0.02;

wave_amp = 0.02;
wave_freq = 0.15;

% ================= 색상 설정 =================
sea_color    = [0.88 0.93 0.96];
ship_color   = [0.08 0.22 0.45];
red_color    = [0.70 0.18 0.16];
blue_color   = [0.12 0.32 0.62];
green_color  = [0.20 0.55 0.28];
obs_color    = [0.25 0.25 0.25];
sensor_color = [0.95 0.60 0.25];
path_color   = [0.45 0.10 0.10];

% ================= 영상 저장 =================
v = VideoWriter('ASV_RL_Result-테스트.mp4', 'MPEG-4');
v.FrameRate = 10;
open(v);

% ================= Figure 설정 =================
fig = figure(1);
set(fig,'Color','w','Position',[100 100 1250 700],'Visible','on');
shg;

for t = 1:T

    path_x(t) = x;
    path_y(t) = y;

    dx = goal(1) - x;
    dy = goal(2) - y;

    distance = sqrt(dx^2 + dy^2);
    targetAngle = atan2(dy, dx);
    headingError = atan2(sin(targetAngle - theta), cos(targetAngle - theta));

    distance_history(t) = distance;
    reward_history(t) = -distance;
    wave_history(t) = wave_amp * sin(wave_freq * t);

    clf;

    % ================= 왼쪽: 시뮬레이션 =================
    subplot(1,2,1);
    hold on;

    rectangle('Position',[-10 -10 20 20], ...
        'FaceColor',sea_color, ...
        'EdgeColor',[0.55 0.62 0.68], ...
        'LineWidth',1.2);

    rectangle('Position',[7 -1.2 2 2.4], ...
        'EdgeColor',green_color, ...
        'LineWidth',2, ...
        'LineStyle','--');

    text(7.15, 1.45, 'Docking Zone', ...
        'FontSize',10, ...
        'Color',green_color, ...
        'FontWeight','bold');

    % ================= 조류 화살표 =================
    quiver(-8.5, -8.2, 0, 1.5, ...
        'LineWidth',2, ...
        'MaxHeadSize',2, ...
        'Color',[0.1 0.35 0.8]);

    text(-9.2, -6.4, 'Current', ...
        'FontSize',10, ...
        'FontWeight','bold', ...
        'Color',[0.1 0.35 0.8]);

    % ================= 파랑 표시 =================
    wave_x = linspace(-9, -5, 100);
    wave_y = -8.8 + 0.18*sin(4*wave_x + 0.2*t);

    plot(wave_x, wave_y, ...
        'LineWidth',2, ...
        'Color',[0.1 0.45 0.7]);

    text(-9.2, -9.4, 'Wave Disturbance', ...
        'FontSize',10, ...
        'FontWeight','bold', ...
        'Color',[0.1 0.45 0.7]);

    % ================= 센서 =================
    fov = pi/3;
    range = 4;
    angle = linspace(-fov/2, fov/2, 60);
    x_sensor = x + range*cos(theta + angle);
    y_sensor = y + range*sin(theta + angle);

    fill([x x_sensor], [y y_sensor], sensor_color, ...
        'FaceAlpha',0.16, ...
        'EdgeColor',sensor_color);

    % ================= 장애물 =================
    for i = 1:size(obs,1)
        rectangle('Position',[obs(i,1)-obs_r, obs(i,2)-obs_r, 2*obs_r, 2*obs_r], ...
            'Curvature',[1 1], ...
            'FaceColor',obs_color);
    end

    % ================= 경로 =================
    plot(path_x(1:t), path_y(1:t), '--', ...
        'Color',path_color, ...
        'LineWidth',1.8);

    % ================= 마커 =================
    rectangle('Position',[red_marker(1)-0.45, red_marker(2)-0.45,0.9,0.9], ...
        'FaceColor',red_color);

    fill(blue_marker(1)+[0 0.55 -0.55], ...
         blue_marker(2)+[0.65 -0.55 -0.55], ...
         blue_color);

    plot(green_marker(1), green_marker(2), 'o', ...
        'MarkerSize',14, ...
        'MarkerFaceColor',green_color, ...
        'MarkerEdgeColor',green_color);

    % ================= 배 =================
    ship_x = [1.2 0.6 -0.8 -1.05 -0.8 0.6];
    ship_y = [0 0.35 0.35 0 -0.35 -0.35];

    R = [cos(theta) -sin(theta);
         sin(theta)  cos(theta)];

    ship = R * [ship_x; ship_y];

    fill(ship(1,:) + x, ship(2,:) + y, ship_color);

    plot([x, x + 1.4*cos(theta)], ...
         [y, y + 1.4*sin(theta)], 'k','LineWidth',2);

    % ================= 텍스트 =================
    info = sprintf(['Step: %d\nDistance: %.2f m\n' ...
                    'Current: %.2f m/s\nWave yaw: %.3f rad'], ...
                    t, distance, current_y, wave_history(t));

    text(-9.3, 9, info, ...
        'FontSize',9.5, ...
        'FontName','Consolas', ...
        'BackgroundColor','w', ...
        'EdgeColor',[0.3 0.3 0.3]);

    title('ASV Autonomous Docking with Current and Wave Disturbance', ...
        'FontSize',13, ...
        'FontWeight','bold');

    xlabel('X Position [m]');
    ylabel('Y Position [m]');
    axis equal;
    axis([-10 10 -10 10]);
    grid on;
    box on;

    % ================= 오른쪽 위: 거리 그래프 =================
    subplot(2,2,2);
    plot(1:t, distance_history(1:t), ...
        'Color',blue_color, ...
        'LineWidth',2);
    grid on;
    title('Distance to Docking Target');
    xlabel('Step');
    ylabel('Distance [m]');
    xlim([1 T]);
    ylim([0 17]);

    % ================= 오른쪽 아래: 파랑 외란 그래프 =================
    subplot(2,2,4);
    plot(1:t, wave_history(1:t), ...
        'Color',path_color, ...
        'LineWidth',2);
    grid on;
    title('Wave Disturbance');
    xlabel('Step');
    ylabel('Yaw Disturbance [rad]');
    xlim([1 T]);
    ylim([-0.06 0.06]);

    % ================= 화면 + 영상 =================
    drawnow;
    pause(0.03);

    frame = getframe(fig);
    writeVideo(v, frame);

    % ================= RL 제어 =================
    state = [x; y; theta; distance; headingError];
    action = getAction(agent, state);

    if iscell(action)
        action = action{1};
    end

    rudder = max(min(action(1),1), -1);
    thrust = max(min(action(2),1), 0);

    dt = 0.2;

    % ================= 선박 운동 모델 + 환경 외란 =================
    wave_yaw = wave_amp * sin(wave_freq * t);

    theta = theta + rudder * dt + wave_yaw * dt;
    theta = atan2(sin(theta), cos(theta));

    x = x + (thrust * cos(theta) + current_x) * dt;
    y = y + (thrust * sin(theta) + current_y) * dt;

    % ================= 종료 조건 =================
    if distance < 0.25
        disp('Docking Success');
        break;
    end

end

close(v);
disp('영상 저장 완료!');