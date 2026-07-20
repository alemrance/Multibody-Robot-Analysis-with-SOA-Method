clear; clc; close all;

%% 1. BAŞLANGIÇ PARAMETRELERİ
t = 0; dt = 0.05; sim_time = 10;
n1 = 6; n2 = 6;

% --- ROBOT 1 (SOL ROBOT) ---
L1_mat = repmat([0.2; 0; 0], 1, n1); 
h1_mat = repmat([0; 0; 1], 1, n1);   % Dönme eksenleri (+Z)
q1_init = [pi/4; -pi/4; pi/8; pi/4; -pi/4; 0];

% --- ROBOT 2 (SAĞ ROBOT) - AYNA SİMETRİSİ ---
L2_mat = repmat([-0.2; 0; 0], 1, n2); % Uzuvlar Sola (-X) uzanır
h2_mat = repmat([0; 0; -1], 1, n2);   % Dönme eksenleri (-Z)
q2_init = [pi/4; -pi/4; pi/8; pi/4; -pi/4; 0];

%% 2. İLK KONUMLARIN GÜVENLİ BÜKÜLMESİ
% (Hiyerarşik kopma hatası olmaması için güvenli fonksiyonla büküyoruz)
[L1_mat, h1_mat] = uzuvlari_guncelle(L1_mat, h1_mat, q1_init);
[L2_mat, h2_mat] = uzuvlari_guncelle(L2_mat, h2_mat, q2_init);

% Matrisleri açık yazabilmek için değişkenlere dağıtma
L1_1=L1_mat(:,1); L2_1=L1_mat(:,2); L3_1=L1_mat(:,3); L4_1=L1_mat(:,4); L5_1=L1_mat(:,5); L6_1=L1_mat(:,6);
h1_1=h1_mat(:,1); h2_1=h1_mat(:,2); h3_1=h1_mat(:,3); h4_1=h1_mat(:,4); h5_1=h1_mat(:,5); h6_1=h1_mat(:,6);

L1_2=L2_mat(:,1); L2_2=L2_mat(:,2); L3_2=L2_mat(:,3); L4_2=L2_mat(:,4); L5_2=L2_mat(:,5); L6_2=L2_mat(:,6);
h1_2=h2_mat(:,1); h2_2=h2_mat(:,2); h3_2=h2_mat(:,3); h4_2=h2_mat(:,4); h5_2=h2_mat(:,5); h6_2=h2_mat(:,6);

%% 3. BASE KONUMLARI VE HIZ 
p0_1 = [-0.4; 0; 0];
p0_2 = [ 0.4; 0; 0];

% Uç noktalar ve Ortak Yük Merkezi (Kutunun Merkezi)
p_uc1 = p0_1 + L1_1 + L2_1 + L3_1 + L4_1 + L5_1 + L6_1;
p_uc2 = p0_2 + L1_2 + L2_2 + L3_2 + L4_2 + L5_2 + L6_2;
Pc = (p_uc1 + p_uc2) / 2;

% Vb SIFIRLANDI!
Vb_fonk = @(t) zeros(6,1);

% Vc SADECE ÇİZGİSEL HIZ (omega yok)
Vc_fonk = @(t) [0; 0; 0; -0.3*sin(t); 0.3*cos(t); 0]; 

figure('Name', 'Ortak Yuk Tasima', 'Color', 'w'); hold on; grid on; axis equal; view(2);
xlim([-1.0 1.0]); ylim([-0.2 1.5]);
title('İki Robot - Ortak Yük (Sadece Çizgisel Hız)'); % DÖNGÜ DIŞINDA SABİT!

kutu_1 = plot(p0_1(1), p0_1(2), 's', 'MarkerSize', 16, 'MarkerFaceColor', 'k');
kutu_2 = plot(p0_2(1), p0_2(2), 's', 'MarkerSize', 16, 'MarkerFaceColor', 'k');

l1_1=plot(0,0,'b-','LineWidth',3); l2_1=plot(0,0,'b-','LineWidth',3); l3_1=plot(0,0,'b-','LineWidth',3); l4_1=plot(0,0,'b-','LineWidth',3); l5_1=plot(0,0,'b-','LineWidth',3); l6_1=plot(0,0,'b-','LineWidth',3);
l1_2=plot(0,0,'b-','LineWidth',3); l2_2=plot(0,0,'b-','LineWidth',3); l3_2=plot(0,0,'b-','LineWidth',3); l4_2=plot(0,0,'b-','LineWidth',3); l5_2=plot(0,0,'b-','LineWidth',3); l6_2=plot(0,0,'b-','LineWidth',3);

% Sadece iki bağımsız uç noktası (Kutu tutar gibi)
ee1 = plot(0,0,'ko','MarkerSize',6,'MarkerFaceColor','r');
ee2 = plot(0,0,'ko','MarkerSize',6,'MarkerFaceColor','r');

iz1 = plot(0,0, 'r--', 'LineWidth', 1); iz1_x=[]; iz1_y=[];
iz2 = plot(0,0, 'b--', 'LineWidth', 1); iz2_x=[]; iz2_y=[];

%% 4. SİMÜLASYON DÖNGÜSÜ
while t < sim_time
    
    Vb = Vb_fonk(t);
    Vc = Vc_fonk(t);
    
    Pc = Pc + Vc(4:6) * dt; % Sanal kutunun merkezi ilerler
    
    % Noktalar
    p1_1=p0_1+L1_1; p2_1=p1_1+L2_1; p3_1=p2_1+L3_1; p4_1=p3_1+L4_1; p5_1=p4_1+L5_1; p6_1=p5_1+L6_1;
    p1_2=p0_2+L1_2; p2_2=p1_2+L2_2; p3_2=p2_2+L3_2; p4_2=p3_2+L4_2; p5_2=p4_2+L5_2; p6_2=p5_2+L6_2;

    % --- H MATRİSLERİ (TÜMÜ DÖNEL, GERÇEK MATRİS FORMATI) ---
    Z_col = zeros(6,1);
    
    h1_b1=[h1_1;0;0;0]; h2_b1=[h2_1;0;0;0]; h3_b1=[h3_1;0;0;0]; h4_b1=[h4_1;0;0;0]; h5_b1=[h5_1;0;0;0]; h6_b1=[h6_1;0;0;0];
    H1 = [
        h1_b1, Z_col, Z_col, Z_col, Z_col, Z_col;
        Z_col, h2_b1, Z_col, Z_col, Z_col, Z_col;
        Z_col, Z_col, h3_b1, Z_col, Z_col, Z_col;
        Z_col, Z_col, Z_col, h4_b1, Z_col, Z_col;
        Z_col, Z_col, Z_col, Z_col, h5_b1, Z_col;
        Z_col, Z_col, Z_col, Z_col, Z_col, h6_b1
    ];

    h1_b2=[h1_2;0;0;0]; h2_b2=[h2_2;0;0;0]; h3_b2=[h3_2;0;0;0]; h4_b2=[h4_2;0;0;0]; h5_b2=[h5_2;0;0;0]; h6_b2=[h6_2;0;0;0];
    H2 = [
        h1_b2, Z_col, Z_col, Z_col, Z_col, Z_col;
        Z_col, h2_b2, Z_col, Z_col, Z_col, Z_col;
        Z_col, Z_col, h3_b2, Z_col, Z_col, Z_col;
        Z_col, Z_col, Z_col, h4_b2, Z_col, Z_col;
        Z_col, Z_col, Z_col, Z_col, h5_b2, Z_col;
        Z_col, Z_col, Z_col, Z_col, Z_col, h6_b2
    ];
           
    % --- PHI MATRİSLERİ (GERÇEK MATRİS FORMATI) ---
    I = eye(6); Z = zeros(6,6);
    p21_1=phi_yap(L1_1); p32_1=phi_yap(L2_1); p43_1=phi_yap(L3_1); p54_1=phi_yap(L4_1); p65_1=phi_yap(L5_1);
    p31_1=p32_1*p21_1; p41_1=p43_1*p31_1; p51_1=p54_1*p41_1; p61_1=p65_1*p51_1; p42_1=p43_1*p32_1; p52_1=p54_1*p42_1; p62_1=p65_1*p52_1; p53_1=p54_1*p43_1; p63_1=p65_1*p53_1; p64_1=p65_1*p54_1;
    
    Phi1 = [
        I,     Z,     Z,     Z,     Z,     Z;
        p21_1, I,     Z,     Z,     Z,     Z;
        p31_1, p32_1, I,     Z,     Z,     Z;
        p41_1, p42_1, p43_1, I,     Z,     Z;
        p51_1, p52_1, p53_1, p54_1, I,     Z;
        p61_1, p62_1, p63_1, p64_1, p65_1, I
    ];
    Phi_t1 = [Z, Z, Z, Z, Z, phi_yap(L6_1)];

    p21_2=phi_yap(L1_2); p32_2=phi_yap(L2_2); p43_2=phi_yap(L3_2); p54_2=phi_yap(L4_2); p65_2=phi_yap(L5_2);
    p31_2=p32_2*p21_2; p41_2=p43_2*p31_2; p51_2=p54_2*p41_2; p61_2=p65_2*p51_2; p42_2=p43_2*p32_2; p52_2=p54_2*p42_2; p62_2=p65_2*p52_2; p53_2=p54_2*p43_2; p63_2=p65_2*p53_2; p64_2=p65_2*p54_2;
    
    Phi2 = [
        I,     Z,     Z,     Z,     Z,     Z;
        p21_2, I,     Z,     Z,     Z,     Z;
        p31_2, p32_2, I,     Z,     Z,     Z;
        p41_2, p42_2, p43_2, I,     Z,     Z;
        p51_2, p52_2, p53_2, p54_2, I,     Z;
        p61_2, p62_2, p63_2, p64_2, p65_2, I
    ];
    Phi_t2 = [Z, Z, Z, Z, Z, phi_yap(L6_2)];
    
    % --- MERKEZDEN UÇLARA GEÇİŞ (SENİN DENKLEMİN) ---
    Phi_tc1 = phi_yap(p6_1 - Pc); 
    Phi_tc2 = phi_yap(p6_2 - Pc); 
    
    % --- DEV MATRİSLER ---
    Z_36x6 = zeros(36,6); Z_36x36 = zeros(36,36); Z_6x36 = zeros(6,36);
    
    H_toplam = [
        H1,     Z_36x6;
        Z_36x6, H2
    ];           
    
    Phi_toplam = [
        Phi1,    Z_36x36;
        Z_36x36, Phi2
    ];      
    
    Phi_t_toplam = [
        Phi_t1, Z_6x36;
        Z_6x36, Phi_t2
    ];   
                    
    Phi_tb_toplam = [
        phi_yap(p6_1 - p0_1);
        phi_yap(p6_2 - p0_2)
    ]; 
    
    Phi_tc_toplam = [
        Phi_tc1;
        Phi_tc2
    ]; 

    % --- TERS KİNEMATİK ---
    J = Phi_t_toplam * Phi_toplam * H_toplam; 
    
    % Açısal hız (omega) OLMADIĞI İÇİN Phi_tc matrisleri iki uca da
    % birebir aynı çizgisel hızı iletecektir. 
    Vt_toplam = Phi_tc_toplam * Vc; 
    
    q_dot_toplam = pinv(J) * (Vt_toplam - Phi_tb_toplam * Vb);
    
    % --- GÜVENLİ ARTIMSAL GÜNCELLEME (HATA BURADA ÇÖZÜLDÜ) ---
    dq1 = q_dot_toplam(1:6) * dt;
    dq2 = q_dot_toplam(7:12) * dt;
    
    [L1_mat, h1_mat] = uzuvlari_guncelle(L1_mat, h1_mat, dq1);
    [L2_mat, h2_mat] = uzuvlari_guncelle(L2_mat, h2_mat, dq2);
    
    L1_1=L1_mat(:,1); L2_1=L1_mat(:,2); L3_1=L1_mat(:,3); L4_1=L1_mat(:,4); L5_1=L1_mat(:,5); L6_1=L1_mat(:,6);
    h1_1=h1_mat(:,1); h2_1=h1_mat(:,2); h3_1=h1_mat(:,3); h4_1=h1_mat(:,4); h5_1=h1_mat(:,5); h6_1=h1_mat(:,6);

    L1_2=L2_mat(:,1); L2_2=L2_mat(:,2); L3_2=L2_mat(:,3); L4_2=L2_mat(:,4); L5_2=L2_mat(:,5); L6_2=L2_mat(:,6);
    h1_2=h2_mat(:,1); h2_2=h2_mat(:,2); h3_2=h2_mat(:,3); h4_2=h2_mat(:,4); h5_2=h2_mat(:,5); h6_2=h2_mat(:,6);

    % --- ÇİZİM ---
    set(l1_1,'XData',[p0_1(1),p1_1(1)],'YData',[p0_1(2),p1_1(2)]); set(l2_1,'XData',[p1_1(1),p2_1(1)],'YData',[p1_1(2),p2_1(2)]); set(l3_1,'XData',[p2_1(1),p3_1(1)],'YData',[p2_1(2),p3_1(2)]); set(l4_1,'XData',[p3_1(1),p4_1(1)],'YData',[p3_1(2),p4_1(2)]); set(l5_1,'XData',[p4_1(1),p5_1(1)],'YData',[p4_1(2),p5_1(2)]); set(l6_1,'XData',[p5_1(1),p6_1(1)],'YData',[p5_1(2),p6_1(2)]);
    set(l1_2,'XData',[p0_2(1),p1_2(1)],'YData',[p0_2(2),p1_2(2)]); set(l2_2,'XData',[p1_2(1),p2_2(1)],'YData',[p1_2(2),p2_2(2)]); set(l3_2,'XData',[p2_2(1),p3_2(1)],'YData',[p2_2(2),p3_2(2)]); set(l4_2,'XData',[p3_2(1),p4_2(1)],'YData',[p3_2(2),p4_2(2)]); set(l5_2,'XData',[p4_2(1),p5_2(1)],'YData',[p4_2(2),p5_2(2)]); set(l6_2,'XData',[p5_2(1),p6_2(1)],'YData',[p5_2(2),p6_2(2)]);
    
    set(ee1,'XData',p6_1(1),'YData',p6_1(2)); 
    set(ee2,'XData',p6_2(1),'YData',p6_2(2)); 
    
    iz1_x(end+1)=p6_1(1); iz1_y(end+1)=p6_1(2); set(iz1,'XData',iz1_x,'YData',iz1_y);
    iz2_x(end+1)=p6_2(1); iz2_y(end+1)=p6_2(2); set(iz2,'XData',iz2_x,'YData',iz2_y);
    
    drawnow; t = t + dt;
end

%% FONKSİYONLAR
function Phi = phi_yap(l)
    l_s = [0, -l(3), l(2); l(3), 0, -l(1); -l(2), l(1), 0];
    Phi = [eye(3), zeros(3); -l_s, eye(3)];
end

function R = rodriguez(h, th)
    K = [0, -h(3), h(2); h(3), 0, -h(1); -h(2), h(1), 0];
    R = eye(3) + sin(th)*K + (1-cos(th))*(K*K);
end

% Hiyerarşik dönme zincirini koruyan güvenli güncelleme fonksiyonu
function [L_yeni, h_yeni] = uzuvlari_guncelle(L_eski, h_eski, dq)
    L_yeni = L_eski;
    h_yeni = h_eski;
    n = size(L_eski, 2);
    for i = 1:n
        R = rodriguez(h_yeni(:,i), dq(i));
        for j = i:n
            L_yeni(:,j) = R * L_yeni(:,j);
            if j < n
                h_yeni(:,j+1) = R * h_yeni(:,j+1);
            end
        end
    end
end