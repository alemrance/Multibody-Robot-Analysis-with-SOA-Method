 clear; clc; close all;

excel_dosya = 'robot_parametreleri.xlsx';

eklem_verisi = readmatrix(excel_dosya, 'Sheet', 'Eklemler');

n           = size(eklem_verisi, 1);
L           = eklem_verisi(:, 2)';
h_eksen     = eklem_verisi(:, 3:5)';
joint_types = eklem_verisi(:, 6)';
q           = eklem_verisi(:, 7);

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