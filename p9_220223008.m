clear; clc; close all;


L1=0.2; L2=0.2; L3=0.2; L4=0.2; L5=0.2; L6=0.2;
l1=[L1;0;0]; l2=[L2;0;0]; l3=[L3;0;0];
l4=[L4;0;0]; l5=[L5;0;0]; l6=[L6;0;0];


h1=[0;0;1]; h2=[0;0;1]; h3=[0;0;1];
h4=[0;0;1]; h5=[0;0;1]; h6=[0;0;1];


q1=pi/2; q2=-pi/6; q3=-pi/6; q4=0; q5=0; q6=0;


L_b  = 0.20;
Base = [-0.6; 0; 0];
pb   = Base + [0; L_b; 0];


Vb = zeros(6,1);


dt       = 0.02;
sim_sure = 10;     
t        = 0;


g    = 9.81;


m1=1.0; m2=1.0; m3=0.8; m4=0.8; m5=0.5; m6=0.3;


kmc1=[L1/2;0;0]; kmc2=[L2/2;0;0]; kmc3=[L3/2;0;0];
kmc4=[L4/2;0;0]; kmc5=[L5/2;0;0]; kmc6=[L6/2;0;0];


Vb_nokta = [0;0;0;0;g;0];

I3=eye(3); Z3=zeros(3); I6=eye(6); Z6=zeros(6); Z61=zeros(6,1);





omega_d  = 2*pi/10;        
r_daire  = 0.15;           



Vt_fonk = @(zaman) [0; 0; 0; ...
                    -r_daire*omega_d*sin(omega_d*zaman); ...
                     r_daire*omega_d*cos(omega_d*zaman); ...
                     0];




tork_kayit = zeros(6, round(sim_sure/dt)+1);   
zaman_kayit = zeros(1, round(sim_sure/dt)+1);
adim = 0;




figure('Color','w','Name','Tek Robot — Dinamik Analiz');
subplot(1,2,1);
hold on; grid on; axis equal;
xlabel('X (m)'); ylabel('Y (m)');
xlim([-1.2 0.8]); ylim([-0.1 1.6]);
title('Robot Animasyonu');


plot(Base(1)+[-0.07,0.07],[0,0],'k-','LineWidth',2.5);
for xi=-0.065:0.025:0.065
    plot(Base(1)+[xi,xi+0.02],[0,-0.035],'k-','LineWidth',1);
end
plot(Base(1),0,'ks','MarkerSize',16,'MarkerFaceColor',[0.3 0.3 0.3]);
plot([Base(1),Base(1)],[0,L_b],'k-','LineWidth',4);


h_link = plot(NaN,NaN,'-','Color',[0.1 0.3 0.9],'LineWidth',3);
h_uc   = plot(NaN,NaN,'o','MarkerSize',14,'MarkerFaceColor','r',...
              'MarkerEdgeColor','k','LineWidth',1.5);
h_iz   = plot(NaN,NaN,'-','Color',[0.85 0.2 0.3],'LineWidth',1.5);
for k=1:6
    heklem(k) = plot(NaN,NaN,'o','MarkerSize',10,...
                     'MarkerFaceColor',[1 0.85 0.1],'MarkerEdgeColor','k');
end
iz_x=[]; iz_y=[];




tic;
while t < sim_sure

    adim = adim + 1;

    
  
    
   

    R0=I3;
    z1=R0*h1; K1=[0,-z1(3),z1(2);z1(3),0,-z1(1);-z1(2),z1(1),0];
    R1=(I3+sin(q1)*K1+(1-cos(q1))*(K1*K1))*R0;
    p1=pb+R1*l1;

    z2=R1*h2; K2=[0,-z2(3),z2(2);z2(3),0,-z2(1);-z2(2),z2(1),0];
    R2=(I3+sin(q2)*K2+(1-cos(q2))*(K2*K2))*R1;
    p2=p1+R2*l2;

    z3=R2*h3; K3=[0,-z3(3),z3(2);z3(3),0,-z3(1);-z3(2),z3(1),0];
    R3=(I3+sin(q3)*K3+(1-cos(q3))*(K3*K3))*R2;
    p3=p2+R3*l3;

    z4=R3*h4; K4=[0,-z4(3),z4(2);z4(3),0,-z4(1);-z4(2),z4(1),0];
    R4=(I3+sin(q4)*K4+(1-cos(q4))*(K4*K4))*R3;
    p4=p3+R4*l4;

    z5=R4*h5; K5=[0,-z5(3),z5(2);z5(3),0,-z5(1);-z5(2),z5(1),0];
    R5=(I3+sin(q5)*K5+(1-cos(q5))*(K5*K5))*R4;
    p5=p4+R5*l5;

    z6=R5*h6; K6=[0,-z6(3),z6(2);z6(3),0,-z6(1);-z6(2),z6(1),0];
    R6=(I3+sin(q6)*K6+(1-cos(q6))*(K6*K6))*R5;
    uc=p5+R6*l6;   

    
    
    H1k=[z1;0;0;0]; H2k=[z2;0;0;0]; H3k=[z3;0;0;0];
    H4k=[z4;0;0;0]; H5k=[z5;0;0;0]; H6k=[z6;0;0;0];

    
   
    H_buyuk = [H1k, Z61, Z61, Z61, Z61, Z61;
               Z61, H2k, Z61, Z61, Z61, Z61;
               Z61, Z61, H3k, Z61, Z61, Z61;
               Z61, Z61, Z61, H4k, Z61, Z61;
               Z61, Z61, Z61, Z61, H5k, Z61;
               Z61, Z61, Z61, Z61, Z61, H6k];

   
  

    r1_v=p1-pb;   skew_r1=[0,-r1_v(3),r1_v(2);r1_v(3),0,-r1_v(1);-r1_v(2),r1_v(1),0]';
    r2_v=p2-p1;   skew_r2=[0,-r2_v(3),r2_v(2);r2_v(3),0,-r2_v(1);-r2_v(2),r2_v(1),0]';
    r3_v=p3-p2;   skew_r3=[0,-r3_v(3),r3_v(2);r3_v(3),0,-r3_v(1);-r3_v(2),r3_v(1),0]';
    r4_v=p4-p3;   skew_r4=[0,-r4_v(3),r4_v(2);r4_v(3),0,-r4_v(1);-r4_v(2),r4_v(1),0]';
    r5_v=p5-p4;   skew_r5=[0,-r5_v(3),r5_v(2);r5_v(3),0,-r5_v(1);-r5_v(2),r5_v(1),0]';
    r6_v=uc-p5;   skew_r6=[0,-r6_v(3),r6_v(2);r6_v(3),0,-r6_v(1);-r6_v(2),r6_v(1),0]';
    rb_v=pb-Base; skew_rb=[0,-rb_v(3),rb_v(2);rb_v(3),0,-rb_v(1);-rb_v(2),rb_v(1),0]';

    phi21=[I3,Z3;skew_r1,I3]; phi32=[I3,Z3;skew_r2,I3]; phi43=[I3,Z3;skew_r3,I3];
    phi54=[I3,Z3;skew_r4,I3]; phi65=[I3,Z3;skew_r5,I3]; phi_uc=[I3,Z3;skew_r6,I3];
    phi_b=[I3,Z3;skew_rb,I3];

    
    phi31=phi32*phi21;
    phi41=phi43*phi31; phi42=phi43*phi32;
    phi51=phi54*phi41; phi52=phi54*phi42; phi53=phi54*phi43;
    phi61=phi65*phi51; phi62=phi65*phi52; phi63=phi65*phi53; phi64=phi65*phi54;

   
    
    Phi_buyuk = [I6,     Z6,     Z6,     Z6,     Z6,     Z6;
                 phi21,  I6,     Z6,     Z6,     Z6,     Z6;
                 phi31,  phi32,  I6,     Z6,     Z6,     Z6;
                 phi41,  phi42,  phi43,  I6,     Z6,     Z6;
                 phi51,  phi52,  phi53,  phi54,  I6,     Z6;
                 phi61,  phi62,  phi63,  phi64,  phi65,  I6];

    
    
    Phi_tb = phi_uc * phi61 * phi_b;

   
    J = phi_uc * Phi_buyuk(31:36,:) * H_buyuk;

    
    
   
    Vt = Vt_fonk(t);
    dq = pinv(J) * (Vt - Phi_tb * Vb);

    
    
  
    w0d=[0;0;0]; v0d=[0;0;0];
    w1d=w0d+z1*dq(1); v1d=v0d+cross(w0d,r1_v);
    w2d=w1d+z2*dq(2); v2d=v1d+cross(w1d,r2_v);
    w3d=w2d+z3*dq(3); v3d=v2d+cross(w2d,r3_v);
    w4d=w3d+z4*dq(4); v4d=v3d+cross(w3d,r4_v);
    w5d=w4d+z5*dq(5); v5d=v4d+cross(w4d,r5_v);
    w6d=w5d+z6*dq(6); v6d=v5d+cross(w5d,r6_v);

    
    
    a1v=[cross(w0d,w1d); cross(w0d,cross(w1d,r1_v))];
    a2v=[cross(w1d,w2d); cross(w1d,cross(w2d,r2_v))];
    a3v=[cross(w2d,w3d); cross(w2d,cross(w3d,r3_v))];
    a4v=[cross(w3d,w4d); cross(w3d,cross(w4d,r4_v))];
    a5v=[cross(w4d,w5d); cross(w4d,cross(w5d,r5_v))];
    a6v=[cross(w5d,w6d); cross(w5d,cross(w6d,r6_v))];
    a_tum=[a1v;a2v;a3v;a4v;a5v;a6v];   

   
   
    


    kmc1g=R1*kmc1; kmc2g=R2*kmc2; kmc3g=R3*kmc3;
    kmc4g=R4*kmc4; kmc5g=R5*kmc5; kmc6g=R6*kmc6;

  
    Icm1g=R1*diag([0;m1*L1^2/12;m1*L1^2/12])*R1';
    Icm2g=R2*diag([0;m2*L2^2/12;m2*L2^2/12])*R2';
    Icm3g=R3*diag([0;m3*L3^2/12;m3*L3^2/12])*R3';
    Icm4g=R4*diag([0;m4*L4^2/12;m4*L4^2/12])*R4';
    Icm5g=R5*diag([0;m5*L5^2/12;m5*L5^2/12])*R5';
    Icm6g=R6*diag([0;m6*L6^2/12;m6*L6^2/12])*R6';

   
   
  
    
    Mk1=uzaysal_eylemsizlik(m1,kmc1g,Icm1g);
    Mk2=uzaysal_eylemsizlik(m2,kmc2g,Icm2g);
    Mk3=uzaysal_eylemsizlik(m3,kmc3g,Icm3g);
    Mk4=uzaysal_eylemsizlik(m4,kmc4g,Icm4g);
    Mk5=uzaysal_eylemsizlik(m5,kmc5g,Icm5g);
    Mk6=uzaysal_eylemsizlik(m6,kmc6g,Icm6g);

   
    M_sp=blkdiag(Mk1,Mk2,Mk3,Mk4,Mk5,Mk6);

   
  
    b1v=kuvvet_bias([w1d;v1d],Mk1);
    b2v=kuvvet_bias([w2d;v2d],Mk2);
    b3v=kuvvet_bias([w3d;v3d],Mk3);
    b4v=kuvvet_bias([w4d;v4d],Mk4);
    b5v=kuvvet_bias([w5d;v5d],Mk5);
    b6v=kuvvet_bias([w6d;v6d],Mk6);
    b_tum=[b1v;b2v;b3v;b4v;b5v;b6v];  
   
    Phi_b_vec=[phi_b;
               phi21*phi_b;
               phi31*phi_b;
               phi41*phi_b;
               phi51*phi_b;
               phi61*phi_b];

   
    V1_uz = [w1d; v1d];
    V2_uz = [w2d; v2d];
    V3_uz = [w3d; v3d];
    V4_uz = [w4d; v4d];
    V5_uz = [w5d; v5d];
    V6_uz = [w6d; v6d];

   
    qdd_tahmin = dq / dt;

   
    Vn1 = phi21  * Vn_b  + H1k*qdd_tahmin(1) + a1v;
    Vn2 = phi32  * Vn1   + H2k*qdd_tahmin(2) + a2v;
    Vn3 = phi43  * Vn2   + H3k*qdd_tahmin(3) + a3v;
    Vn4 = phi54  * Vn3   + H4k*qdd_tahmin(4) + a4v;
    Vn5 = phi65  * Vn4   + H5k*qdd_tahmin(5) + a5v;
    Vn6 = phi_uc  * Vn5   + H6k*qdd_tahmin(6) + a6v;

 
    f7 = zeros(6,1);   % Ft = 0

    f6 = phi_uc'  * f7   + Mk6*Vn6 + b6v;
    f5 = phi65'   * f6   + Mk5*Vn5 + b5v;
    f4 = phi54'   * f5   + Mk4*Vn4 + b4v;
    f3 = phi43'   * f4   + Mk3*Vn3 + b3v;
    f2 = phi32'   * f3   + Mk2*Vn2 + b2v;
    f1 = phi21'   * f2   + Mk1*Vn1 + b1v;

   
    Ft = zeros(6,1);   % uç kuvveti yok
    tork_geriye = [H1k' * f1;
                   H2k' * f2;
                   H3k' * f3;
                   H4k' * f4;
                   H5k' * f5;
                   H6k' * f6];
    tork = tork_geriye + J' * Ft;

    


    q1=q1+dq(1)*dt; q2=q2+dq(2)*dt; q3=q3+dq(3)*dt;
    q4=q4+dq(4)*dt; q5=q5+dq(5)*dt; q6=q6+dq(6)*dt;

  
    tork_kayit(:,adim) = tork;
    zaman_kayit(adim)  = t;

  
    nokta_dizisi=[pb,p1,p2,p3,p4,p5,uc];
    set(h_link,'XData',nokta_dizisi(1,:),'YData',nokta_dizisi(2,:));
    eklem_noktalar=[pb,p1,p2,p3,p4,p5];
    for k=1:6; set(heklem(k),'XData',eklem_noktalar(1,k),'YData',eklem_noktalar(2,k)); end
    set(h_uc,'XData',uc(1),'YData',uc(2));
    iz_x(end+1)=uc(1); iz_y(end+1)=uc(2);
    set(h_iz,'XData',iz_x,'YData',iz_y);

    drawnow;
    while toc < t+dt; end
    t = t + dt;
end


gecerli_adim = adim;
tork_kayit   = tork_kayit(:, 1:gecerli_adim);
zaman_kayit  = zaman_kayit(1:gecerli_adim);

figure('Color','w','Name','Eklem Torklarının Değişimi');
renkler = lines(6);
for k=1:6
    subplot(3,2,k);
    plot(zaman_kayit, tork_kayit(k,:), 'Color', renkler(k,:), 'LineWidth', 2);
    grid on;
    xlabel('Zaman (s)');
    ylabel('Tork (Nm)');
    title(['Eklem ' num2str(k) ' — \tau_' num2str(k)]);
    yline(0,'k--','LineWidth',0.8);
end
sgtitle('Eklem Torklarının Zamana Göre Değişimi', 'FontSize', 13);

fprintf('\n=== Son Adım Eklem Torkları ===\n');
for k=1:6
    fprintf('  tau%d = %.4f Nm\n', k, tork_kayit(k,end));
end


function Mk = uzaysal_eylemsizlik(m, kmc, Icm)
   
    I3f = eye(3);
    skew_kmc = [0,-kmc(3),kmc(2); kmc(3),0,-kmc(1); -kmc(2),kmc(1),0];
    J_O = Icm - m*(skew_kmc*skew_kmc);
    Mk  = [ J_O,          m*skew_kmc;
            -m*skew_kmc,  m*I3f     ];
end

function bk = kuvvet_bias(V6, Mk)
    
    w = V6(1:3);  v = V6(4:6);
    f = Mk * V6;
    bk = [ cross(w, f(1:3)) + cross(v, f(4:6));
           cross(w, f(4:6)) ];
end