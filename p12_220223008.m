clear; clc; close all;




excel_dosya = 'robot_dinamik.xlsx';


param_tablo = readtable(excel_dosya, 'Sheet', 'Parameters', ...
                        'ReadVariableNames', true, ...
                        'VariableNamingRule', 'preserve');

param = containers.Map(param_tablo.Parametre, param_tablo.Value);

n        = round(param('n'));
L        = param('L');
L_b      = param('L_b');
Base     = [param('Base_x'); param('Base_y'); param('Base_z')];
g        = param('g');
dt       = param('dt');
sim_sure = param('sim_sure');
omega_d  = param('omega_d');
r_daire  = param('r_daire');

L_vec = L * ones(1,n);

fprintf('=== Excel Parametreleri ===\n');
fprintf('  Eklem sayisi : %d\n', n);
fprintf('  Link uzunlugu: %.3f m\n', L);
fprintf('  Sim suresi   : %.1f s\n', sim_sure);


link_tablo = readtable(excel_dosya, 'Sheet', 'LinkProperties', ...
                       'ReadVariableNames', true, ...
                       'VariableNamingRule', 'preserve');
m_vec = link_tablo.Kutle_kg';   % 1xn
h_mat = [link_tablo.h_x'; ...
         link_tablo.h_y'; ...
         link_tablo.h_z'];       % 3xn

fprintf('  Kutleler     : '); fprintf('%.2f ', m_vec); fprintf('\n');


aci_tablo = readtable(excel_dosya, 'Sheet', 'InitialAngles', ...
                      'ReadVariableNames', true, ...
                      'VariableNamingRule', 'preserve');
q = aci_tablo.q0_rad;   % nx1
q = q(:);

fprintf('  Baslangic q  : '); fprintf('%.4f ', q); fprintf('\n');


ft_tablo = readtable(excel_dosya, 'Sheet', 'EndEffectorForce', ...
                     'ReadVariableNames', true, ...
                     'VariableNamingRule', 'preserve');
Ft_sabit = ft_tablo.Value;   % 6x1
Ft_sabit = Ft_sabit(1:6);

fprintf('  Ft (sabit)   : '); fprintf('%.2f ', Ft_sabit); fprintf('\n\n');


Ft_fonk = @(zaman) Ft_sabit;




I3 = eye(3); Z3 = zeros(3);
I6 = eye(6); Z6 = zeros(6); Z61 = zeros(6,1);
pb       = Base + [0; L_b; 0];
Vb       = zeros(6,1);
Vb_nokta = [0;0;0;0;g;0];


Vt_fonk = @(zaman) [0; 0; 0;
                    -r_daire*omega_d*sin(omega_d*zaman);
                     r_daire*omega_d*cos(omega_d*zaman);
                     0];




n_adim      = round(sim_sure/dt);
tork_kayit  = zeros(n, n_adim);
zaman_kayit = zeros(1, n_adim);
adim        = 0;




figure('Color','w','Name','Dinamik Analiz — Excel Girişli');
subplot(1,2,1); hold on; grid on; axis equal;
xlabel('X (m)'); ylabel('Y (m)');
xlim([-1.2 0.8]); ylim([-0.1 1.8]);
title([num2str(n) ' Eklemli Robot — Excel Parametreleri']);

plot(Base(1)+[-0.07,0.07],[0,0],'k-','LineWidth',2.5);
for xi=-0.065:0.025:0.065
    plot(Base(1)+[xi,xi+0.02],[0,-0.035],'k-','LineWidth',1);
end
plot(Base(1),0,'ks','MarkerSize',16,'MarkerFaceColor',[0.3 0.3 0.3]);
plot([Base(1),Base(1)],[0,L_b],'k-','LineWidth',4);

h_link = plot(NaN,NaN,'-','Color',[0.1 0.3 0.9],'LineWidth',3);
h_uc   = plot(NaN,NaN,'o','MarkerSize',14,'MarkerFaceColor','r','MarkerEdgeColor','k','LineWidth',1.5);
h_iz   = plot(NaN,NaN,'-','Color',[0.85 0.2 0.3],'LineWidth',1.5);
h_ft   = quiver(0,0,0,0,'g','LineWidth',2,'MaxHeadSize',0.5,'AutoScale','off');
heklem = gobjects(n,1);
for k=1:n
    heklem(k)=plot(NaN,NaN,'o','MarkerSize',10,...
        'MarkerFaceColor',[1 0.85 0.1],'MarkerEdgeColor','k');
end
iz_x  = zeros(1, n_adim);
iz_y  = zeros(1, n_adim);
iz_say = 0;




tic;
t = 0;
while t < sim_sure

    adim = adim + 1;

    
    R = cell(n+1,1); R{1} = I3;
    p = cell(n+1,1); p{1} = pb;
    z = cell(n,1);
    for k=1:n
        z{k}   = R{k} * h_mat(:,k);
        Kmat   = [0,-z{k}(3),z{k}(2); z{k}(3),0,-z{k}(1); -z{k}(2),z{k}(1),0];
        R{k+1} = (I3 + sin(q(k))*Kmat + (1-cos(q(k)))*(Kmat*Kmat)) * R{k};
        p{k+1} = p{k} + R{k+1} * [L_vec(k);0;0];
    end
    uc = p{n+1};

    
    H = cell(n,1);
    for k=1:n; H{k} = [z{k}; 0; 0; 0]; end

   
    phi = cell(n,1);
    for k=1:n
        r_k    = p{k+1} - p{k};
        skew_r = [0,-r_k(3),r_k(2); r_k(3),0,-r_k(1); -r_k(2),r_k(1),0]';
        phi{k} = [I3, Z3; skew_r, I3];
    end
    r_uc    = uc - p{n};
    skew_uc = [0,-r_uc(3),r_uc(2); r_uc(3),0,-r_uc(1); -r_uc(2),r_uc(1),0]';
    phi_uc  = [I3, Z3; skew_uc, I3];
    r_b     = pb - Base;
    skew_b  = [0,-r_b(3),r_b(2); r_b(3),0,-r_b(1); -r_b(2),r_b(1),0]';
    phi_b   = [I3, Z3; skew_b, I3];

    phi_cum = cell(n,1); phi_cum{1} = phi{1};
    for k=2:n; phi_cum{k} = phi{k} * phi_cum{k-1}; end

    
    Phi_buyuk = zeros(6*n, 6*n);
    for satir=1:n
        for sutun=1:n
            if satir==sutun
                Phi_buyuk((satir-1)*6+1:satir*6,(sutun-1)*6+1:sutun*6) = I6;
            elseif satir>sutun
                blok = phi{sutun};
                for ara=sutun+1:satir-1; blok = phi{ara}*blok; end
                Phi_buyuk((satir-1)*6+1:satir*6,(sutun-1)*6+1:sutun*6) = blok;
            end
        end
    end

   
    H_buyuk = zeros(6*n, n);
    for k=1:n; H_buyuk((k-1)*6+1:k*6, k) = H{k}; end

    Phi_b_vec = zeros(6*n, 6);
    for k=1:n; Phi_b_vec((k-1)*6+1:k*6,:) = phi_cum{k}*phi_b; end

    
    Phi_son = Phi_buyuk((n-1)*6+1:n*6, :);
    J       = phi_uc * Phi_son * H_buyuk;
    Phi_tb  = phi_uc * phi_cum{n} * phi_b;

    
    Vt = Vt_fonk(t);
    dq = pinv(J) * (Vt - Phi_tb * Vb);

    
    w = cell(n+1,1); v = cell(n+1,1);
    w{1} = zeros(3,1); v{1} = zeros(3,1);
    for k=1:n
        r_k    = p{k+1} - p{k};
        w{k+1} = w{k} + z{k}*dq(k);
        v{k+1} = v{k} + cross(w{k}, r_k);
    end

  
    a = cell(n,1);
    for k=1:n
        r_k  = p{k+1} - p{k};
        a{k} = [cross(w{k},w{k+1}); cross(w{k},cross(w{k+1},r_k))];
    end

    
    Mk = cell(n,1);
    for k=1:n
        kmc_g = R{k+1} * [L_vec(k)/2; 0; 0];
        Icm_g = R{k+1} * diag([0; m_vec(k)*L_vec(k)^2/12; m_vec(k)*L_vec(k)^2/12]) * R{k+1}';
        Mk{k} = uzaysal_eylemsizlik(m_vec(k), kmc_g, Icm_g);
    end

   
    b = cell(n,1);
    for k=1:n; b{k} = kuvvet_onvargi([w{k+1}; v{k+1}], Mk{k}); end

   
    qdd_tahmin = dq / dt;
    Vn = cell(n+1,1); Vn{1} = Vb_nokta;
    for k=1:n
        Vn{k+1} = phi{k}*Vn{k} + H{k}*qdd_tahmin(k) + a{k};
    end

   
    Ft = Ft_fonk(t);
    f  = cell(n+1,1);
    f{n+1} = zeros(6,1);   
    for k=n:-1:1
        if k==n
            f{k} = phi_uc'  * f{k+1} + Mk{k}*Vn{k+1} + b{k};
        else
            f{k} = phi{k+1}' * f{k+1} + Mk{k}*Vn{k+1} + b{k};
        end
    end

    
    tork_geriye = zeros(n,1);
    for k=1:n; tork_geriye(k) = H{k}' * f{k}; end
    tork = tork_geriye + J' * Ft;

    
    q = q + dq * dt;

    
    tork_kayit(:,adim) = tork;
    zaman_kayit(adim)  = t;

    
    px = zeros(1,n+1); py = zeros(1,n+1);
    px(1)=pb(1); py(1)=pb(2);
    for k=1:n; px(k+1)=p{k+1}(1); py(k+1)=p{k+1}(2); end
    set(h_link,'XData',px,'YData',py);
    for k=1:n; set(heklem(k),'XData',p{k+1}(1),'YData',p{k+1}(2)); end
    set(h_uc,'XData',uc(1),'YData',uc(2));
    iz_say=iz_say+1; iz_x(iz_say)=uc(1); iz_y(iz_say)=uc(2);
    set(h_iz,'XData',iz_x(1:iz_say),'YData',iz_y(1:iz_say));
    Ft_olcek=0.02;
    set(h_ft,'XData',uc(1),'YData',uc(2),...
             'UData',Ft(4)*Ft_olcek,'VData',Ft(5)*Ft_olcek);
    drawnow;
    while toc < t+dt; end
    t = t + dt;
end




tork_kayit  = tork_kayit(:,1:adim);
zaman_kayit = zaman_kayit(1:adim);

satir_say = ceil(n/2);
figure('Color','w','Name','Eklem Torklarının Değişimi');
renkler = lines(n);
for k=1:n
    subplot(satir_say,2,k);
    plot(zaman_kayit, tork_kayit(k,:),'Color',renkler(k,:),'LineWidth',2);
    grid on; xlabel('Zaman (s)'); ylabel('Tork (Nm)');
    title(['Eklem ' num2str(k) ' — \tau_' num2str(k)]);
    yline(0,'k--','LineWidth',0.8);
end
sgtitle('Eklem Torklarının Değişimi (Excel Girişli)','FontSize',13);

fprintf('\n=== Son Adım Torkları ===\n');
for k=1:n; fprintf('  tau%d = %.4f Nm\n', k, tork_kayit(k,end)); end




function Mk = uzaysal_eylemsizlik(m, kmc, Icm)
    I3f = eye(3);
    skew_kmc = [0,-kmc(3),kmc(2); kmc(3),0,-kmc(1); -kmc(2),kmc(1),0];
    J_O = Icm - m*(skew_kmc*skew_kmc);
    Mk  = [J_O, m*skew_kmc; -m*skew_kmc, m*I3f];
end

function bk = kuvvet_onvargi(V6, Mk)
    w=V6(1:3); v=V6(4:6); f=Mk*V6;
    bk=[cross(w,f(1:3))+cross(v,f(4:6)); cross(w,f(4:6))];
end