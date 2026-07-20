clear; clc; close all;

excel_dosya = 'robot_parametreleri.xlsx';

eklem_verisi = readmatrix(excel_dosya, 'Sheet', 'Eklemler');

L(1) = eklem_verisi(1, 2);
L(2) = eklem_verisi(2, 2);
L(3) = eklem_verisi(3, 2);
L(4) = eklem_verisi(4, 2);
L(5) = eklem_verisi(5, 2);
L(6) = eklem_verisi(6, 2);

h1 = [eklem_verisi(1, 3); eklem_verisi(1, 4); eklem_verisi(1, 5)];
h2 = [eklem_verisi(2, 3); eklem_verisi(2, 4); eklem_verisi(2, 5)];
h3 = [eklem_verisi(3, 3); eklem_verisi(3, 4); eklem_verisi(3, 5)];
h4 = [eklem_verisi(4, 3); eklem_verisi(4, 4); eklem_verisi(4, 5)];
h5 = [eklem_verisi(5, 3); eklem_verisi(5, 4); eklem_verisi(5, 5)];
h6 = [eklem_verisi(6, 3); eklem_verisi(6, 4); eklem_verisi(6, 5)];

tip1 = eklem_verisi(1, 6);
tip2 = eklem_verisi(2, 6);
tip3 = eklem_verisi(3, 6);
tip4 = eklem_verisi(4, 6);
tip5 = eklem_verisi(5, 6);
tip6 = eklem_verisi(6, 6);

q1 = eklem_verisi(1, 7);
q2 = eklem_verisi(2, 7);
q3 = eklem_verisi(3, 7);
q4 = eklem_verisi(4, 7);
q5 = eklem_verisi(5, 7);
q6 = eklem_verisi(6, 7);

yorunge_data = readcell(excel_dosya, 'Sheet', 'Yorunge');

ee_wx_str = char(string(yorunge_data{3, 2}));
ee_wy_str = char(string(yorunge_data{4, 2}));
ee_wz_str = char(string(yorunge_data{5, 2}));
ee_vx_str = char(string(yorunge_data{6, 2}));
ee_vy_str = char(string(yorunge_data{7, 2}));
ee_vz_str = char(string(yorunge_data{8, 2}));

Vt_fonk = str2func(['@(t) [', ee_wx_str, '; ', ee_wy_str, '; ', ee_wz_str, '; ', ee_vx_str, '; ', ee_vy_str, '; ', ee_vz_str, ']']);

base_wx_str = char(string(yorunge_data{10, 2}));
base_wy_str = char(string(yorunge_data{11, 2}));
base_wz_str = char(string(yorunge_data{12, 2}));
base_vx_str = char(string(yorunge_data{13, 2}));
base_vy_str = char(string(yorunge_data{14, 2}));
base_vz_str = char(string(yorunge_data{15, 2}));

Vb_fonk = str2func(['@(t) [', base_wx_str, '; ', base_wy_str, '; ', base_wz_str, '; ', base_vx_str, '; ', base_vy_str, '; ', base_vz_str, ']']);

t        = 0;
dt       = 0.05;
sim_time = 10;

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

    Phi1 = phi_hesapla(p1 - p0);
    Phi2 = phi_hesapla(p2 - p1);
    Phi3 = phi_hesapla(p3 - p2);
    Phi4 = phi_hesapla(p4 - p3);
    Phi5 = phi_hesapla(p5 - p4);
    Phi6 = phi_hesapla(p6 - p5);

    Phi_t_1 = Phi6 * Phi5 * Phi4 * Phi3 * Phi2 * Phi1;
    Phi_t_2 = Phi6 * Phi5 * Phi4 * Phi3 * Phi2;
    Phi_t_3 = Phi6 * Phi5 * Phi4 * Phi3;
    Phi_t_4 = Phi6 * Phi5 * Phi4;
    Phi_t_5 = Phi6 * Phi5;
    Phi_t_6 = Phi6;

    Phi_tb = Phi_t_1;

    J(:,1) = Phi_t_1 * H1;
    J(:,2) = Phi_t_2 * H2;
    J(:,3) = Phi_t_3 * H3;
    J(:,4) = Phi_t_4 * H4;
    J(:,5) = Phi_t_5 * H5;
    J(:,6) = Phi_t_6 * H6;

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