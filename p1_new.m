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
h3 = [0; 0; 1];
h4 = [0; 0; 1];
h5 = [0; 0; 1];
h6 = [0; 0; 1];

q1 = pi/3;
q2 = pi/4;
q3 = pi/3;
q4 = -pi/4;
q5 = pi/3;
q6 = -pi/6;

t        = 0;
dt       = 0.05;
sim_time = 10;

Vt_fonk = @(t) [0; 0; 0;  0.3; 0; 0];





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


    H1 = [h1;    0; 0; 0];
    H2 = [R1*h2; 0; 0; 0];
    H3 = [R2*h3; 0; 0; 0];
    H4 = [R3*h4; 0; 0; 0];
    H5 = [R4*h5; 0; 0; 0];
    H6 = [R5*h6; 0; 0; 0];

    H = zeros(36, 6);
    H(1:6,   1) = H1;
    H(7:12,  2) = H2;
    H(13:18, 3) = H3;
    H(19:24, 4) = H4;
    H(25:30, 5) = H5;
    H(31:36, 6) = H6;


    p0 = [0; 0; 0];
    p1 = p0 + R1 * [L(1); 0; 0];
    p2 = p1 + R2 * [L(2); 0; 0];
    p3 = p2 + R3 * [L(3); 0; 0];
    p4 = p3 + R4 * [L(4); 0; 0];
    p5 = p4 + R5 * [L(5); 0; 0];
    p6 = p5 + R6 * [L(6); 0; 0];

    % --- KUCUK PHI MATRISLERI ---
    % Her biri ardisik iki eklem arasi vektorlerden
    Phi_1b = phi_hesapla(p1 - p0);
    Phi_21 = phi_hesapla(p2 - p1);
    Phi_32 = phi_hesapla(p3 - p2);
    Phi_43 = phi_hesapla(p4 - p3);
    Phi_54 = phi_hesapla(p5 - p4);
    Phi_t5 = phi_hesapla(p6 - p5);

    % --- ARA PHI DEGERLERI ---
    % Phi_31 = Phi_32 * Phi_21
    % Phi_41 = Phi_43 * Phi_31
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
  
    % --- BUYUK PHI MATRISI (6n x 6n = 36x36) ---
    Phi = zeros(36, 36);

    Phi(1:6,   1:6)   = eye(6);
    Phi(7:12,  7:12)  = eye(6);
    Phi(13:18, 13:18) = eye(6);
    Phi(19:24, 19:24) = eye(6);
    Phi(25:30, 25:30) = eye(6);
    Phi(31:36, 31:36) = eye(6);

    Phi(7:12,  1:6)   = Phi_21;
    Phi(13:18, 1:6)   = Phi_31;
    Phi(13:18, 7:12)  = Phi_32;
    Phi(19:24, 1:6)   = Phi_41;
    Phi(19:24, 7:12)  = Phi_42;
    Phi(19:24, 13:18) = Phi_43;
    Phi(25:30, 1:6)   = Phi_51;
    Phi(25:30, 7:12)  = Phi_52;
    Phi(25:30, 13:18) = Phi_53;
    Phi(25:30, 19:24) = Phi_54;
    Phi(31:36, 1:6)   = Phi_t1;
    Phi(31:36, 7:12)  = Phi_t2;
    Phi(31:36, 13:18) = Phi_t3;
    Phi(31:36, 19:24) = Phi_t4;
    Phi(31:36, 25:30) = Phi_t5;

    % --- PHI_T MATRISI (6 x 36) ---
    Phi_t = [Phi_t1, Phi_t2, Phi_t3, Phi_t4, Phi_t5, eye(6)];
    
    % --- JACOBIAN ---
    % J = Phi_t * Phi * H
    J = Phi_t * Phi * H;
    

    disp(size(Phi_t))
    disp(size(Phi))
    disp(size(H))
    disp(J)
    break
disp('J matrisi:')
disp(J)
disp('q_dot:')
Vt = Vt_fonk(t);
q_dot = pinv(J) * Vt;
disp(q_dot)
break

    % --- TERS KINEMATIK ---
    Vt = Vt_fonk(t);
    q_dot = pinv(J) * Vt;

    % --- EKLEM ACILARINI GUNCELLE ---
    % delta_theta = theta_dot * dt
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