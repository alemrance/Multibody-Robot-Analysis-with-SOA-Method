clear; clc; close all;

%% 1. Başlangıç Parametreleri
n = 8; 
t = 0;
dt = 0.05;
sim_time = 10;

% Eklem Tipleri (1: Dönel, 0: Prizmatik)
j_type = [1, 1, 0, 1, 1, 1, 0, 1]; 

% Başlangıç uzuv uzunlukları (L matrisi: 3 satır, n sütun)
L = [0.5, 0.4, 0.3, 0.3, 0.2, 0.2, 0.2, 0.3; 
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0; 
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0];

% Dönme/Uzanma eksenleri (h matrisi: 3 satır, n sütun)
h = [0, 0, 0, 0, 0, 0, 0, 0; 
     0, 0, 1, 0, 0, 0, 1, 0;  % 3. eklem Y ekseninde (prizmatik için)
     1, 1, 0, 1, 1, 1, 0, 1];

% Başlangıç Değerleri (Açılar veya uzama miktarları)
q_init = [pi/3, pi/4, 0.0, -pi/4, pi/3, -pi/6, 0, pi/4]; 

%% 2. İlk Konumun (Home Configuration) Kurulması
for i = 1:n
    if j_type(i) == 1
        % Dönel eklem: Kendisini ve sonrakileri döndür
        R = rodriguez(h(:,i), q_init(i));
        for j = i:n
            L(:,j) = R * L(:,j);
            if j < n
                h(:,j+1) = R * h(:,j+1);
            end
        end
    else
        % Prizmatik eklem: Sadece kendi boyunu uzat
        L(:,i) = L(:,i) + q_init(i) * h(:,i);
    end
end

%% 3. Görselleştirme Ayarları
Vb_fonk = @(t) [0; 0; 0; 0; 0; 0]; % Hareketli platform (Y yönünde)
Vt_fonk = @(t) [0; 0; 0; -0.4*sin(t); 0.4*cos(t); 0]; % Dairesel yörünge

figure(1); hold on; grid on; axis equal; view(2);
xlim([-3 3]); ylim([-3 3]); % Sınırları elle sabit verdik (vecnorm sildik)

plot(0, 0, 's', 'MarkerSize', 14, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k');

% Çizim nesnelerini tutmak için basit 0 dizileri oluştur
link_plots = zeros(1, n);
eklem_plots = zeros(1, n);

for i = 1:n
    if j_type(i) == 1
        link_plots(i) = plot(0,0, 'b-', 'LineWidth', 3); % Dönel Mavi
    else
        link_plots(i) = plot(0,0, 'g-', 'LineWidth', 3); % Prizmatik Yeşil
    end
    eklem_plots(i) = plot(0,0, 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'y');
end

ee = plot(0,0, 'k*', 'MarkerSize', 12);
iz = plot(0,0, 'r-', 'LineWidth', 1.5); 
iz_x = []; iz_y = [];

p0 = [0; 0; 0]; % Başlangıç noktası (Base)

%% 4. SİMÜLASYON DÖNGÜSÜ
while t < sim_time
    
    % --- BASE HAREKETİ ---
    Vb = Vb_fonk(t);
    p0 = p0 + Vb(4:6) * dt; 
    
    % --- UZUV NOKTALARINI HESAPLA ---
    P = zeros(3, n+1);
    P(:,1) = p0;
    for i = 1:n
        P(:,i+1) = P(:,i) + L(:,i);
    end
    
    % --- A. H MATRİSİ HESABI ---
    H = zeros(6*n, n);
    for i = 1:n
        satir_basla = 6*(i-1) + 1;
        satir_bitis = 6*i;
        
        if j_type(i) == 1
            H(satir_basla:satir_bitis, i) = [h(:,i); 0; 0; 0];
        else
            H(satir_basla:satir_bitis, i) = [0; 0; 0; h(:,i)];
        end
    end
    
    % --- B. BÜYÜK PHI MATRİSİ HESABI ---
    % 1. Adım: Önce komşu uzuvlar arasındaki küçük phi'leri (phi21, phi32) bul
    phi_kucuk = zeros(6, 6, n-1);
    for i = 1:n-1
        phi_kucuk(:,:,i) = phi_hesapla(L(:,i)); 
    end
    
    % 2. Adım: Devasa alt üçgensel matrisi doldur
    Phi = eye(6*n);
    for i = 2:n
        for j = 1:i-1
            
            % j'den i'ye kadar olan küçük phi'leri zincirleme çarp
            carpim = eye(6);
            for k = i-1 : -1 : j
                carpim = carpim * phi_kucuk(:,:,k);
            end
            
            % Çıkan sonucu büyük matriste doğru yere yaz
            satir_basla = 6*(i-1) + 1;
            satir_bitis = 6*i;
            sutun_basla = 6*(j-1) + 1;
            sutun_bitis = 6*j;
            
            Phi(satir_basla:satir_bitis, sutun_basla:sutun_bitis) = carpim;
        end
    end
    
    % --- C. PHI_T MATRİSİ HESABI ---
    Phi_t = zeros(6, 6*n);
    phi_tn = phi_hesapla(L(:,n)); % Son eklemden uca (tool) geçiş
    
    sutun_basla = 6*(n-1) + 1;
    sutun_bitis = 6*n;
    Phi_t(:, sutun_basla:sutun_bitis) = phi_tn;
    
    % --- D. KİNEMATİK ÇÖZÜM ---
    J = Phi_t * Phi * H;
    Vt = Vt_fonk(t);
    Phi_tb = phi_hesapla(P(:,end) - p0); 
    
    q_dot = pinv(J) * (Vt - Phi_tb * Vb);
    dq = q_dot * dt; 
    
    % --- E. ARTIMSAL GÜNCELLEME (RODRIGUEZ) ---
    for i = 1:n
        if j_type(i) == 1
            R = rodriguez(h(:,i), dq(i));
            for j = i:n
                L(:,j) = R * L(:,j);
                if j < n
                    h(:,j+1) = R * h(:,j+1);
                end
            end
        else
            L(:,i) = L(:,i) + dq(i) * h(:,i);
        end
    end

    % --- F. ÇİZİM GÜNCELLEMESİ ---
    P(:,1) = p0;
    for i = 1:n
        P(:,i+1) = P(:,i) + L(:,i);
        
        set(link_plots(i), 'XData', [P(1,i), P(1,i+1)], 'YData', [P(2,i), P(2,i+1)]);
        set(eklem_plots(i), 'XData', P(1,i), 'YData', P(2,i));
    end
    
    set(ee, 'XData', P(1,end), 'YData', P(2,end));
    iz_x(end+1) = P(1,end); iz_y(end+1) = P(2,end);
    set(iz, 'XData', iz_x, 'YData', iz_y);
    
    title(['Zaman: ', num2str(t, '%.2f'), ' s | Eklem Sayısı: ', num2str(n)]);
    drawnow;
    t = t + dt;
end

%% YARDIMCI FONKSİYONLAR
function Phi = phi_hesapla(l)
    l_s = [0, -l(3), l(2); l(3), 0, -l(1); -l(2), l(1), 0];
    Phi = [eye(3), zeros(3); -l_s, eye(3)];
end

function R = rodriguez(h, th)
    K = [0, -h(3), h(2); h(3), 0, -h(1); -h(2), h(1), 0];
    R = eye(3) + sin(th)*K + (1-cos(th))*(K*K);
end