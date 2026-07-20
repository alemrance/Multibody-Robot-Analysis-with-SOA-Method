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

q1 = pi/3;
q2 = pi/4;
q3 = 0;
q4 = -pi/4;
q5 = pi/3;
q6 = -pi/6;

t        = 0;
dt       = 0.05;
sim_time = 10;

Vt_fonk = @(t) [0; 0; 0; + 0.1*cos(t);  + 0.1*sin(t); 0];

H1 = [h1; 0; 0; 0];
H2 = [h2; 0; 0; 0];
H3 = [h3; 0; 0; 0];
H4 = [h4; 0; 0; 0];
H5 = [h5; 0; 0; 0];
H6 = [h6; 0; 0; 0];

figure(1)
hold on
grid on
axis equal
total_L = L(1) + L(2) + L(3) + L(4) + L(5) + L(6);
xlim([-total_L*1.3, total_L*1.3])
ylim([-total_L*1.3, total_L*1.3])
xlabel('X (m)')
ylabel('Y (m)')

plot(0, 0, 's', 'MarkerSize', 14, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5)

R1 = rodriguez(h1, q1);
R2 = R1 * rodriguez(h2, q2);
R3 = R2 * rodriguez(h3, q3);
R4 = R3 * rodriguez(h4, q4);
R5 = R4 * rodriguez(h5, q5);
R6 = R5 * rodriguez(h6, q6);

p0 = [0; 0; 0];
p1 = p0 + R1 * [L(1); 0; 0];
p2 = p1 + R2 * [L(2); 0; 0];
p3 = p2 + R3 * [L(3); 0; 0];
p4 = p3 + R4 * [L(4); 0; 0];
p5 = p4 + R5 * [L(5); 0; 0];
p6 = p5 + R6 * [L(6); 0; 0];

link1 = plot([p0(1), p1(1)], [p0(2), p1(2)], 'b-', 'LineWidth', 3);
link2 = plot([p1(1), p2(1)], [p1(2), p2(2)], 'b-', 'LineWidth', 3);
link3 = plot([p2(1), p3(1)], [p2(2), p3(2)], 'b-', 'LineWidth', 3);
link4 = plot([p3(1), p4(1)], [p3(2), p4(2)], 'b-', 'LineWidth', 3);
link5 = plot([p4(1), p5(1)], [p4(2), p5(2)], 'b-', 'LineWidth', 3);
link6 = plot([p5(1), p6(1)], [p5(2), p6(2)], 'b-', 'LineWidth', 3);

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

drawnow

while t < sim_time

    R1 = rodriguez(h1, q1);
    R2 = R1 * rodriguez(h2, q2);
    R3 = R2 * rodriguez(h3, q3);
    R4 = R3 * rodriguez(h4, q4);
    R5 = R4 * rodriguez(h5, q5);
    R6 = R5 * rodriguez(h6, q6);

    p0 = [0; 0; 0];
    p1 = p0 + R1 * [L(1); 0; 0];
    p2 = p1 + R2 * [L(2); 0; 0];
    p3 = p2 + R3 * [L(3); 0; 0];
    p4 = p3 + R4 * [L(4); 0; 0];
    p5 = p4 + R5 * [L(5); 0; 0];
    p6 = p5 + R6 * [L(6); 0; 0];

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

    J(:,1) = Phi_t_1 * H1;
    J(:,2) = Phi_t_2 * H2;
    J(:,3) = Phi_t_3 * H3;
    J(:,4) = Phi_t_4 * H4;
    J(:,5) = Phi_t_5 * H5;
    J(:,6) = Phi_t_6 * H6;

    Vt = Vt_fonk(t);

    q_dot = pinv(J) * Vt;

    q1 = q1 + q_dot(1) * dt;
    q2 = q2 + q_dot(2) * dt;
    q3 = q3 + q_dot(3) * dt;
    q4 = q4 + q_dot(4) * dt;
    q5 = q5 + q_dot(5) * dt;
    q6 = q6 + q_dot(6) * dt;

    t = t + dt;

    R1 = rodriguez(h1, q1);
    R2 = R1 * rodriguez(h2, q2);
    R3 = R2 * rodriguez(h3, q3);
    R4 = R3 * rodriguez(h4, q4);
    R5 = R4 * rodriguez(h5, q5);
    R6 = R5 * rodriguez(h6, q6);

    p1 = p0 + R1 * [L(1); 0; 0];
    p2 = p1 + R2 * [L(2); 0; 0];
    p3 = p2 + R3 * [L(3); 0; 0];
    p4 = p3 + R4 * [L(4); 0; 0];
    p5 = p4 + R5 * [L(5); 0; 0];
    p6 = p5 + R6 * [L(6); 0; 0];

    set(link1, 'XData', [p0(1), p1(1)], 'YData', [p0(2), p1(2)])
    set(link2, 'XData', [p1(1), p2(1)], 'YData', [p1(2), p2(2)])
    set(link3, 'XData', [p2(1), p3(1)], 'YData', [p2(2), p3(2)])
    set(link4, 'XData', [p3(1), p4(1)], 'YData', [p3(2), p4(2)])
    set(link5, 'XData', [p4(1), p5(1)], 'YData', [p4(2), p5(2)])
    set(link6, 'XData', [p5(1), p6(1)], 'YData', [p5(2), p6(2)])

    set(eklem2, 'XData', p1(1), 'YData', p1(2))
    set(eklem3, 'XData', p2(1), 'YData', p2(2))
    set(eklem4, 'XData', p3(1), 'YData', p3(2))
    set(eklem5, 'XData', p4(1), 'YData', p4(2))
    set(eklem6, 'XData', p5(1), 'YData', p5(2))

    set(ee, 'XData', p6(1), 'YData', p6(2))

    iz_x(end+1) = p6(1);
    iz_y(end+1) = p6(2);
    set(iz, 'XData', iz_x, 'YData', iz_y)

    title(['t = ', num2str(t, '%.2f'), ' s  |  EE: x=', num2str(p6(1), '%.3f'), '  y=', num2str(p6(2), '%.3f')])

    drawnow

end


function Phi = phi_hesapla(l)
    l_skew = [  0,    -l(3),  l(2);
                l(3),  0,    -l(1);
               -l(2),  l(1),  0   ];
    Phi = [eye(3),   zeros(3,3);
           -l_skew,  eye(3)   ];
end

function R = rodriguez(h, theta)
    K = [  0,    -h(3),  h(2);
           h(3),  0,    -h(1);
          -h(2),  h(1),  0   ];
    R = eye(3) + sin(theta)*K + (1 - cos(theta))*(K*K);
end