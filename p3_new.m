clear; clc; close all;

n = 6;

L(1) = 0.5;
L(2) = 0.4;
L(3) = 0.3;
L(4) = 0.3;
L(5) = 0.2;
L(6) = 0.2;

h1 = [0; 0; 1];
h2 = [0; 0; 1];
h3 = [0; 1; 0];
h4 = [0; 0; 1];
h5 = [0; 0; 1];
h6 = [0; 0; 1];

tip1 = 1;
tip2 = 1;
tip3 = 0;
tip4 = 1;
tip5 = 1;
tip6 = 1;

q1 = pi/3;
q2 = pi/4;
q3 = 0.0;
q4 = -pi/4;
q5 = pi/3;
q6 = -pi/6;

t        = 0;
dt       = 0.05;
sim_time = 10;

Vt_fonk = @(t) [0; 0; 0; 0.1*cos(t); 0.1*sin(t); 0];
Vb_fonk = @(t) [0; 0; 0; 0.03; 0; 0];

p_base = [0; 0; 0];

figure(1)
hold on
grid on
axis equal
total_L = L(1) + L(2) + L(3) + L(4) + L(5) + L(6);
xlim([-total_L*2, total_L*2])
ylim([-total_L*1.5, total_L*1.5])
xlabel('X (m)')
ylabel('Y (m)')

base_kare = plot(p_base(1), p_base(2), 's', 'MarkerSize', 14, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);

[p0, p1, p2, p3, p4, p5, p6, R1, R2, R3, R4, R5, R6] = ik6(L, h1, h2, h3, h4, h5, h6, tip1, tip2, tip3, tip4, tip5, tip6, q1, q2, q3, q4, q5, q6, p_base);

c1 = 'b'; if tip1 == 0, c1 = 'g'; end
c2 = 'b'; if tip2 == 0, c2 = 'g'; end
c3 = 'b'; if tip3 == 0, c3 = 'g'; end
c4 = 'b'; if tip4 == 0, c4 = 'g'; end
c5 = 'b'; if tip5 == 0, c5 = 'g'; end
c6 = 'b'; if tip6 == 0, c6 = 'g'; end

link1 = plot([p0(1), p1(1)], [p0(2), p1(2)], [c1 '-'], 'LineWidth', 3);
link2 = plot([p1(1), p2(1)], [p1(2), p2(2)], [c2 '-'], 'LineWidth', 3);
link3 = plot([p2(1), p3(1)], [p2(2), p3(2)], [c3 '-'], 'LineWidth', 3);
link4 = plot([p3(1), p4(1)], [p3(2), p4(2)], [c4 '-'], 'LineWidth', 3);
link5 = plot([p4(1), p5(1)], [p4(2), p5(2)], [c5 '-'], 'LineWidth', 3);
link6 = plot([p5(1), p6(1)], [p5(2), p6(2)], [c6 '-'], 'LineWidth', 3);

eklem1 = plot(p0(1), p0(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
eklem2 = plot(p1(1), p1(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
eklem3 = plot(p2(1), p2(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
eklem4 = plot(p3(1), p3(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
eklem5 = plot(p4(1), p4(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
eklem6 = plot(p5(1), p5(2), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');

ee = plot(p6(1), p6(2), 'r*', 'MarkerSize', 12, 'LineWidth', 2);

iz_x = p6(1);
iz_y = p6(2);
iz = plot(iz_x, iz_y, 'r-', 'LineWidth', 1);

base_iz_x = p_base(1);
base_iz_y = p_base(2);
base_iz = plot(base_iz_x, base_iz_y, 'y--', 'LineWidth', 1);

drawnow

while t < sim_time

    Vb = Vb_fonk(t);
    p_base = p_base + Vb(4:6) * dt;

    [p0, p1, p2, p3, p4, p5, p6, R1, R2, R3, R4, R5, R6] = ik6(L, h1, h2, h3, h4, h5, h6, tip1, tip2, tip3, tip4, tip5, tip6, q1, q2, q3, q4, q5, q6, p_base);

    if tip1 == 1, H1 = [h1;    0; 0; 0]; else, H1 = [0; 0; 0; h1];    end
    if tip2 == 1, H2 = [R1*h2; 0; 0; 0]; else, H2 = [0; 0; 0; R1*h2]; end
    if tip3 == 1, H3 = [R2*h3; 0; 0; 0]; else, H3 = [0; 0; 0; R2*h3]; end
    if tip4 == 1, H4 = [R3*h4; 0; 0; 0]; else, H4 = [0; 0; 0; R3*h4]; end
    if tip5 == 1, H5 = [R4*h5; 0; 0; 0]; else, H5 = [0; 0; 0; R4*h5]; end
    if tip6 == 1, H6 = [R5*h6; 0; 0; 0]; else, H6 = [0; 0; 0; R5*h6]; end

    % Kucuk Phi matrisleri (ardisik iki eklem arasi)
    Phi_1b = phi_hesapla(p1 - p0);
    Phi_21 = phi_hesapla(p2 - p1);
    Phi_32 = phi_hesapla(p3 - p2);
    Phi_43 = phi_hesapla(p4 - p3);
    Phi_54 = phi_hesapla(p5 - p4);
    Phi_t5 = phi_hesapla(p6 - p5);

    % Ara Phi degerleri (carpimla)
    Phi_31 = Phi_32 * Phi_21;
    Phi_41 = Phi_43 * Phi_31;
    Phi_51 = Phi_54 * Phi_41;
    Phi_t1 = Phi_t5 * Phi_51;

    Phi_42 = Phi_43 * Phi_32;
    Phi_52 = Phi_54 * Phi_42;
    Phi_t2 = Phi_t5 * Phi_52;

    Phi_53 = Phi_54 * Phi_43;
    Phi_t3 = Phi_t5 * Phi_53;

    Phi_t4 = Phi_t5 * Phi_54;

    % Buyuk Phi matrisi (6n x 6(n+1) = 36x42)
    % Base + 6 eklem = 7 blok
    Phi = zeros(36, 42);
    Phi(1:6,   1:6)   = eye(6);     % base
    Phi(7:12,  7:12)  = eye(6);     % eklem 1
    Phi(13:18, 13:18) = eye(6);     % eklem 2
    Phi(19:24, 19:24) = eye(6);     % eklem 3
    Phi(25:30, 25:30) = eye(6);     % eklem 4
    Phi(31:36, 31:36) = eye(6);     % eklem 5

    Phi(7:12,  1:6)   = Phi_1b;
    Phi(13:18, 1:6)   = Phi_21 * Phi_1b;
    Phi(13:18, 7:12)  = Phi_21;
    Phi(19:24, 1:6)   = Phi_31 * Phi_1b;
    Phi(19:24, 7:12)  = Phi_31;
    Phi(19:24, 13:18) = Phi_32;
    Phi(25:30, 1:6)   = Phi_41 * Phi_1b;
    Phi(25:30, 7:12)  = Phi_41;
    Phi(25:30, 13:18) = Phi_42;
    Phi(25:30, 19:24) = Phi_43;
    Phi(31:36, 1:6)   = Phi_51 * Phi_1b;
    Phi(31:36, 7:12)  = Phi_51;
    Phi(31:36, 13:18) = Phi_52;
    Phi(31:36, 19:24) = Phi_53;
    Phi(31:36, 25:30) = Phi_54;

    % Phi_tb: base'den EE'ye
    Phi_tb = Phi_t1 * Phi_1b;

    % Phi_t matrisi (6 x 6n = 6x36)
    % [Phi_tb, Phi_t1, Phi_t2, Phi_t3, Phi_t4, Phi_t5]
    Phi_t = [Phi_tb, Phi_t1, Phi_t2, Phi_t3, Phi_t4, Phi_t5];

    % H matrisi (6(n+1) x n = 42x6) - base icin sifir blok
    H = zeros(42, 6);
    H(7:12,  1) = H1;
    H(13:18, 2) = H2;
    H(19:24, 3) = H3;
    H(25:30, 4) = H4;
    H(31:36, 5) = H5;
    H(37:42, 6) = H6;

    % Jacobian: J = Phi_t * Phi * H
    J = Phi_t * Phi * H;

    Vt = Vt_fonk(t);

    q_dot = pinv(J) * (Vt - Phi_tb * Vb);

    q1 = q1 + q_dot(1) * dt;
    q2 = q2 + q_dot(2) * dt;
    q3 = q3 + q_dot(3) * dt;
    q4 = q4 + q_dot(4) * dt;
    q5 = q5 + q_dot(5) * dt;
    q6 = q6 + q_dot(6) * dt;

    t = t + dt;

    [p0, p1, p2, p3, p4, p5, p6, R1, R2, R3, R4, R5, R6] = ik6(L, h1, h2, h3, h4, h5, h6, tip1, tip2, tip3, tip4, tip5, tip6, q1, q2, q3, q4, q5, q6, p_base);

    set(base_kare, 'XData', p_base(1), 'YData', p_base(2))

    set(link1, 'XData', [p0(1), p1(1)], 'YData', [p0(2), p1(2)])
    set(link2, 'XData', [p1(1), p2(1)], 'YData', [p1(2), p2(2)])
    set(link3, 'XData', [p2(1), p3(1)], 'YData', [p2(2), p3(2)])
    set(link4, 'XData', [p3(1), p4(1)], 'YData', [p3(2), p4(2)])
    set(link5, 'XData', [p4(1), p5(1)], 'YData', [p4(2), p5(2)])
    set(link6, 'XData', [p5(1), p6(1)], 'YData', [p5(2), p6(2)])

    set(eklem1, 'XData', p0(1), 'YData', p0(2))
    set(eklem2, 'XData', p1(1), 'YData', p1(2))
    set(eklem3, 'XData', p2(1), 'YData', p2(2))
    set(eklem4, 'XData', p3(1), 'YData', p3(2))
    set(eklem5, 'XData', p4(1), 'YData', p4(2))
    set(eklem6, 'XData', p5(1), 'YData', p5(2))

    set(ee, 'XData', p6(1), 'YData', p6(2))

    iz_x(end+1) = p6(1);
    iz_y(end+1) = p6(2);
    set(iz, 'XData', iz_x, 'YData', iz_y)

    base_iz_x(end+1) = p_base(1);
    base_iz_y(end+1) = p_base(2);
    set(base_iz, 'XData', base_iz_x, 'YData', base_iz_y)

    title(['t = ', num2str(t, '%.2f'), ' s  |  EE: (', num2str(p6(1), '%.2f'), ', ', num2str(p6(2), '%.2f'), ')  |  Base: (', num2str(p_base(1), '%.2f'), ', ', num2str(p_base(2), '%.2f'), ')'])

    drawnow

end


function [p0, p1, p2, p3, p4, p5, p6, R1, R2, R3, R4, R5, R6] = ik6(L, h1, h2, h3, h4, h5, h6, tip1, tip2, tip3, tip4, tip5, tip6, q1, q2, q3, q4, q5, q6, p_base)
    p0 = p_base;

    if tip1 == 1
        R1 = rodriguez(h1, q1);
        v1 = R1 * [L(1); 0; 0];
    else
        R1 = eye(3);
        v1 = L(1)*[1;0;0] + q1*h1;
    end
    p1 = p0 + v1;

    if tip2 == 1
        R2 = R1 * rodriguez(h2, q2);
        v2 = R2 * [L(2); 0; 0];
    else
        R2 = R1;
        v2 = R1 * (L(2)*[1;0;0] + q2*h2);
    end
    p2 = p1 + v2;

    if tip3 == 1
        R3 = R2 * rodriguez(h3, q3);
        v3 = R3 * [L(3); 0; 0];
    else
        R3 = R2;
        v3 = R2 * (L(3)*[1;0;0] + q3*h3);
    end
    p3 = p2 + v3;

    if tip4 == 1
        R4 = R3 * rodriguez(h4, q4);
        v4 = R4 * [L(4); 0; 0];
    else
        R4 = R3;
        v4 = R3 * (L(4)*[1;0;0] + q4*h4);
    end
    p4 = p3 + v4;

    if tip5 == 1
        R5 = R4 * rodriguez(h5, q5);
        v5 = R5 * [L(5); 0; 0];
    else
        R5 = R4;
        v5 = R4 * (L(5)*[1;0;0] + q5*h5);
    end
    p5 = p4 + v5;

    if tip6 == 1
        R6 = R5 * rodriguez(h6, q6);
        v6 = R6 * [L(6); 0; 0];
    else
        R6 = R5;
        v6 = R5 * (L(6)*[1;0;0] + q6*h6);
    end
    p6 = p5 + v6;
end

function Phi = phi_hesapla(l)
    l_skew = [  0,    -l(3),  l(2);
                l(3),  0,    -l(1);
               -l(2),  l(1),  0   ];
    Phi = [eye(3),   zeros(3,3);
           -l_skew,  eye(3)   ];
end

function R = rodriguez(h, theta)
    h = h / norm(h);
    K = [  0,    -h(3),  h(2);
           h(3),  0,    -h(1);
          -h(2),  h(1),  0   ];
    R = eye(3) + sin(theta)*K + (1 - cos(theta))*(K*K);
end
    R = eye(3) + sin(theta)*K + (1 - cos(theta))*(K*K);
