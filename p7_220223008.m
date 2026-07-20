clear; clc; close all;

n = 6;

L = [0.5, 0.4, 0.3, 0.3, 0.2, 0.2];

h_eksen_baslangic = [0, 0, 1, 0, 0, 0, 0, 0, 0, 0;
                     0, 0, 0, 0, 0, 0, 0, 0, 0, 0;
                     1, 1, 0, 1, 1, 1, 1, 1, 1, 1];
h_eksen = h_eksen_baslangic(:, 1:n);

joint_types = [1, 1, 0, 1, 1, 1];

q_baslangic = [pi/3, pi/4, 0.0, -pi/4, pi/3, -pi/6, pi/4, pi/6, pi/3, -pi/4];
q = q_baslangic(1:n)';

t        = 0;
dt       = 0.05;
sim_time = 10;

Vt_fonk = @(t) [0; 0; 0; 0.1*cos(t); 0.1*sin(t); 0];
Vb_fonk = @(t) [0; 0; 0; 0.03; 0; 0];

p_base = [0; 0; 0];

H = zeros(6*n, n);
for i = 1:n
    h_i = h_eksen(:, i);
    if joint_types(i) == 1
        Hi = [h_i; 0; 0; 0];
    else
        Hi = [0; 0; 0; h_i];
    end
    H(6*(i-1)+1 : 6*i, i) = Hi;
end

figure(1)
hold on
grid on
axis equal
total_L = sum(L);
xlim([-total_L*2, total_L*2])
ylim([-total_L*1.5, total_L*1.5])
xlabel('X (m)')
ylabel('Y (m)')

base_kare = plot(p_base(1), p_base(2), 's', 'MarkerSize', 14, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);

[p, R_list] = ileri_kinematik(n, L, h_eksen, joint_types, q, p_base);

link_handles  = zeros(n, 1);
eklem_handles = zeros(n, 1);

for i = 1:n
    if joint_types(i) == 1
        link_color = 'b';
    else
        link_color = 'g';
    end
    link_handles(i)  = plot([p(1,i), p(1,i+1)], [p(2,i), p(2,i+1)], [link_color, '-'], 'LineWidth', 3);
    eklem_handles(i) = plot(p(1,i), p(2,i), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
end

ee = plot(p(1,n+1), p(2,n+1), 'r*', 'MarkerSize', 12, 'LineWidth', 2);

iz_x = p(1,n+1);
iz_y = p(2,n+1);
iz = plot(iz_x, iz_y, 'r-', 'LineWidth', 1);

base_iz_x = p_base(1);
base_iz_y = p_base(2);
base_iz = plot(base_iz_x, base_iz_y, 'y--', 'LineWidth', 1);

drawnow

while t < sim_time

    Vb = Vb_fonk(t);
    p_base = p_base + Vb(4:6) * dt;

    [p, R_list] = ileri_kinematik(n, L, h_eksen, joint_types, q, p_base);

    Phi_list = cell(n, 1);
    for i = 1:n
        if i == 1
            l_vec = p(:, 2) - p_base;
        else
            l_vec = p(:, i+1) - p(:, i);
        end
        Phi_list{i} = phi_hesapla(l_vec);
    end

    Phi_tb = eye(6);
    for k = n:-1:1
        Phi_tb = Phi_tb * Phi_list{k};
    end

    J = zeros(6, n);
    for i = 1:n
        Phi_t_i = eye(6);
        for k = n:-1:i
            Phi_t_i = Phi_t_i * Phi_list{k};
        end

        h_i = h_eksen(:, i);
        if i == 1
            R_onceki = eye(3);
        else
            R_onceki = R_list{i-1};
        end
        h_global = R_onceki * h_i;

        if joint_types(i) == 1
            Hi = [h_global; 0; 0; 0];
        else
            Hi = [0; 0; 0; h_global];
        end

        J(:, i) = Phi_t_i * Hi;
    end

    Vt = Vt_fonk(t);

    q_dot = pinv(J) * (Vt - Phi_tb * Vb);

    q = q + q_dot * dt;

    t = t + dt;

    [p, R_list] = ileri_kinematik(n, L, h_eksen, joint_types, q, p_base);

    set(base_kare, 'XData', p_base(1), 'YData', p_base(2))

    for i = 1:n
        set(link_handles(i),  'XData', [p(1,i), p(1,i+1)], 'YData', [p(2,i), p(2,i+1)])
        set(eklem_handles(i), 'XData', p(1,i),              'YData', p(2,i))
    end

    set(ee, 'XData', p(1,n+1), 'YData', p(2,n+1))

    iz_x(end+1) = p(1,n+1);
    iz_y(end+1) = p(2,n+1);
    set(iz, 'XData', iz_x, 'YData', iz_y)

    base_iz_x(end+1) = p_base(1);
    base_iz_y(end+1) = p_base(2);
    set(base_iz, 'XData', base_iz_x, 'YData', base_iz_y)

    title(['n = ', num2str(n), ' | t = ', num2str(t, '%.2f'), ' s | EE: (', num2str(p(1,n+1), '%.2f'), ', ', num2str(p(2,n+1), '%.2f'), ') | Base: (', num2str(p_base(1), '%.2f'), ', ', num2str(p_base(2), '%.2f'), ')'])

    drawnow

end


function [p, R_list] = ileri_kinematik(n, L, h_eksen, joint_types, q, p_base)
    p = zeros(3, n+1);
    p(:, 1) = p_base;
    R_list = cell(n, 1);
    R_kumulatif = eye(3);
    for i = 1:n
        if joint_types(i) == 1
            R_i = rodriguez(h_eksen(:,i), q(i));
            R_kumulatif = R_kumulatif * R_i;
            link_vec = R_kumulatif * [L(i); 0; 0];
        else
            R_i = eye(3);
            R_kumulatif = R_kumulatif * R_i;
            link_vec = R_kumulatif * (L(i)*[1;0;0] + q(i)*h_eksen(:,i));
        end
        R_list{i} = R_kumulatif;
        p(:, i+1) = p(:, i) + link_vec;
    end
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