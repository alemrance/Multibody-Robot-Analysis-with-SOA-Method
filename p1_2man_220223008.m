clear; clc; close all;


L_b = 0.15;
L   = 0.20;


l1_1=[L;0;0]; l2_1=[L;0;0]; l3_1=[L;0;0];
l4_1=[L;0;0]; l5_1=[L;0;0]; l6_1=[L;0;0];
h1_1=[0;0;1]; h2_1=[0;0;1]; h3_1=[0;0;1];
h4_1=[0;0;1]; h5_1=[0;0;1]; h6_1=[0;0;1];
jtype1 = [1,1,1,1,1,1];
q1_1= pi/2+pi/5; q2_1=-pi/5; q3_1=-pi/5; q4_1=-pi/8; q5_1=-pi/8; q6_1=0;
Base1 = [-0.2; 0; 0];


l1_2=[-L;0;0]; l2_2=[-L;0;0]; l3_2=[-L;0;0];
l4_2=[-L;0;0]; l5_2=[-L;0;0]; l6_2=[-L;0;0];
h1_2=[0;0;-1]; h2_2=[0;0;-1]; h3_2=[0;0;-1];
h4_2=[0;0;-1]; h5_2=[0;0;-1]; h6_2=[0;0;-1];
jtype2 = [1,1,1,1,1,1];
q1_2= pi/2+pi/5; q2_2=-pi/5; q3_2=-pi/5; q4_2=-pi/8; q5_2=-pi/8; q6_2=0;
Base2 = [ 0.2; 0; 0];

pb1 = Base1 + [0; L_b; 0];
pb2 = Base2 + [0; L_b; 0];

I3=eye(3); Z3=zeros(3); I6=eye(6); Z6=zeros(6); Z61=zeros(6,1);
dt=0.02; sim_time=10; t=0;


omega_c = pi/10;
Vc_fonk = @(tau) [ 0;        %% t başka bir yerde kullanıldığı için tau dedim. 
                   0;       
                   omega_c;  
                   0;        
                   0;        
                   0 ];      


V_b = [ 0;    
        0;    
        0;    
        0.;    
        0;    
        0 ]; 


figure('Color','w','Name','İki Robot — Ortak Cisim SOA');
hold on; grid on; axis equal;
xlabel('X (m)'); ylabel('Y (m)');
xlim([-1.1 1.1]); ylim([-0.1 1.6]);
title('İki Robot — Ortak Daire (Vc=[0;0;\omega;0;0;0])');

% Base 1
plot(Base1(1)+[-0.06,0.06],[0,0],'k-','LineWidth',2.5);
for xi=-0.055:0.022:0.055
    plot(Base1(1)+[xi,xi+0.018],[0,-0.03],'k-','LineWidth',1);
end
plot(Base1(1),0,'ks','MarkerSize',15,'MarkerFaceColor',[0.3 0.3 0.3]);
plot([Base1(1),Base1(1)],[0,L_b],'k-','LineWidth',4);

% Base 2
plot(Base2(1)+[-0.06,0.06],[0,0],'k-','LineWidth',2.5);
for xi=-0.055:0.022:0.055
    plot(Base2(1)+[xi,xi+0.018],[0,-0.03],'k-','LineWidth',1);
end
plot(Base2(1),0,'ks','MarkerSize',15,'MarkerFaceColor',[0.3 0.3 0.3]);
plot([Base2(1),Base2(1)],[0,L_b],'k-','LineWidth',4);


h_link1=plot(NaN,NaN,'-','Color',[0.1 0.3 0.9],'LineWidth',3);
h_link2=plot(NaN,NaN,'-','Color',[0.1 0.3 0.9],'LineWidth',3);
h_ee1=plot(NaN,NaN,'o','MarkerSize',14,'MarkerFaceColor','r','MarkerEdgeColor','k','LineWidth',1.5);
h_ee2=plot(NaN,NaN,'o','MarkerSize',14,'MarkerFaceColor','r','MarkerEdgeColor','k','LineWidth',1.5);
h_iz1=plot(NaN,NaN,'-','Color',[0.85 0.2 0.3],'LineWidth',1.5);
h_iz2=plot(NaN,NaN,'-','Color',[0.2 0.5 0.85],'LineWidth',1.5);
h_Pc=plot(NaN,NaN,'k+','MarkerSize',14,'LineWidth',2);

for k=1:6
    if jtype1(k)==1
        hj1(k)=plot(NaN,NaN,'o','MarkerSize',10,'MarkerFaceColor',[1.0 0.85 0.1],'MarkerEdgeColor','k','LineWidth',1.2);
    else
        hj1(k)=plot(NaN,NaN,'s','MarkerSize',12,'MarkerFaceColor',[0.2 0.8 0.3],'MarkerEdgeColor','k','LineWidth',1.2);
    end
    if jtype2(k)==1
        hj2(k)=plot(NaN,NaN,'o','MarkerSize',10,'MarkerFaceColor',[1.0 0.85 0.1],'MarkerEdgeColor','k','LineWidth',1.2);
    else
        hj2(k)=plot(NaN,NaN,'s','MarkerSize',12,'MarkerFaceColor',[0.2 0.8 0.3],'MarkerEdgeColor','k','LineWidth',1.2);
    end
end

iz1_x=[]; iz1_y=[]; iz2_x=[]; iz2_y=[];




tic;

while t < sim_time

    %%  İK ROBOT 1 
    R0=eye(3);

    z1=R0*h1_1; K=[0,-z1(3),z1(2);z1(3),0,-z1(1);-z1(2),z1(1),0];
    if jtype1(1)==1; R1=(I3+sin(q1_1)*K+(1-cos(q1_1))*(K*K))*R0; else; R1=R0; end
    if jtype1(1)==0; p1=pb1+R0*h1_1*q1_1+R1*l1_1; else; p1=pb1+R1*l1_1; end

    z2=R1*h2_1; K=[0,-z2(3),z2(2);z2(3),0,-z2(1);-z2(2),z2(1),0];
    if jtype1(2)==1; R2=(I3+sin(q2_1)*K+(1-cos(q2_1))*(K*K))*R1; else; R2=R1; end
    if jtype1(2)==0; p2=p1+R1*h2_1*q2_1+R2*l2_1; else; p2=p1+R2*l2_1; end

    z3=R2*h3_1; K=[0,-z3(3),z3(2);z3(3),0,-z3(1);-z3(2),z3(1),0];
    if jtype1(3)==1; R3=(I3+sin(q3_1)*K+(1-cos(q3_1))*(K*K))*R2; else; R3=R2; end
    if jtype1(3)==0; p3=p2+R2*h3_1*q3_1+R3*l3_1; else; p3=p2+R3*l3_1; end

    z4=R3*h4_1; K=[0,-z4(3),z4(2);z4(3),0,-z4(1);-z4(2),z4(1),0];
    if jtype1(4)==1; R4=(I3+sin(q4_1)*K+(1-cos(q4_1))*(K*K))*R3; else; R4=R3; end
    if jtype1(4)==0; p4=p3+R3*h4_1*q4_1+R4*l4_1; else; p4=p3+R4*l4_1; end

    z5=R4*h5_1; K=[0,-z5(3),z5(2);z5(3),0,-z5(1);-z5(2),z5(1),0];
    if jtype1(5)==1; R5=(I3+sin(q5_1)*K+(1-cos(q5_1))*(K*K))*R4; else; R5=R4; end
    if jtype1(5)==0; p5=p4+R4*h5_1*q5_1+R5*l5_1; else; p5=p4+R5*l5_1; end

    z6=R5*h6_1; K=[0,-z6(3),z6(2);z6(3),0,-z6(1);-z6(2),z6(1),0];
    if jtype1(6)==1; R6=(I3+sin(q6_1)*K+(1-cos(q6_1))*(K*K))*R5; else; R6=R5; end
    if jtype1(6)==0; pe1=p5+R5*h6_1*q6_1+R6*l6_1; else; pe1=p5+R6*l6_1; end

    %% İK ROBOT 2 
    R0=eye(3);

    z1b=R0*h1_2; K=[0,-z1b(3),z1b(2);z1b(3),0,-z1b(1);-z1b(2),z1b(1),0];
    if jtype2(1)==1; R1b=(I3+sin(q1_2)*K+(1-cos(q1_2))*(K*K))*R0; else; R1b=R0; end
    if jtype2(1)==0; p1b=pb2+R0*h1_2*q1_2+R1b*l1_2; else; p1b=pb2+R1b*l1_2; end

    z2b=R1b*h2_2; K=[0,-z2b(3),z2b(2);z2b(3),0,-z2b(1);-z2b(2),z2b(1),0];
    if jtype2(2)==1; R2b=(I3+sin(q2_2)*K+(1-cos(q2_2))*(K*K))*R1b; else; R2b=R1b; end
    if jtype2(2)==0; p2b=p1b+R1b*h2_2*q2_2+R2b*l2_2; else; p2b=p1b+R2b*l2_2; end

    z3b=R2b*h3_2; K=[0,-z3b(3),z3b(2);z3b(3),0,-z3b(1);-z3b(2),z3b(1),0];
    if jtype2(3)==1; R3b=(I3+sin(q3_2)*K+(1-cos(q3_2))*(K*K))*R2b; else; R3b=R2b; end
    if jtype2(3)==0; p3b=p2b+R2b*h3_2*q3_2+R3b*l3_2; else; p3b=p2b+R3b*l3_2; end

    z4b=R3b*h4_2; K=[0,-z4b(3),z4b(2);z4b(3),0,-z4b(1);-z4b(2),z4b(1),0];
    if jtype2(4)==1; R4b=(I3+sin(q4_2)*K+(1-cos(q4_2))*(K*K))*R3b; else; R4b=R3b; end
    if jtype2(4)==0; p4b=p3b+R3b*h4_2*q4_2+R4b*l4_2; else; p4b=p3b+R4b*l4_2; end

    z5b=R4b*h5_2; K=[0,-z5b(3),z5b(2);z5b(3),0,-z5b(1);-z5b(2),z5b(1),0];
    if jtype2(5)==1; R5b=(I3+sin(q5_2)*K+(1-cos(q5_2))*(K*K))*R4b; else; R5b=R4b; end
    if jtype2(5)==0; p5b=p4b+R4b*h5_2*q5_2+R5b*l5_2; else; p5b=p4b+R5b*l5_2; end

    z6b=R5b*h6_2; K=[0,-z6b(3),z6b(2);z6b(3),0,-z6b(1);-z6b(2),z6b(1),0];
    if jtype2(6)==1; R6b=(I3+sin(q6_2)*K+(1-cos(q6_2))*(K*K))*R5b; else; R6b=R5b; end
    if jtype2(6)==0; pe2=p5b+R5b*h6_2*q6_2+R6b*l6_2; else; pe2=p5b+R6b*l6_2; end

    
    
    Pc = (pe1 + pe2) / 2;

    
    lc1 = Pc - pe1;   % Robot 1: C'den pe1'e vektör
    lc2 = Pc - pe2;   % Robot 2: C'den pe2'e vektör  

    lc1_skew = [0,-lc1(3),lc1(2); lc1(3),0,-lc1(1); -lc1(2),lc1(1),0]';
    lc2_skew = [0,-lc2(3),lc2(2); lc2(3),0,-lc2(1); -lc2(2),lc2(1),0]';

    Phi_tc1 = [I3,Z3; -lc1_skew,I3];
    Phi_tc2 = [I3,Z3; -lc2_skew,I3];

    %%  H MATRİSİ — ROBOT 1 
    if jtype1(1)==1; H1_b=[z1;0;0;0];  else; H1_b=[0;0;0;z1];  end
    if jtype1(2)==1; H2_b=[z2;0;0;0];  else; H2_b=[0;0;0;z2];  end
    if jtype1(3)==1; H3_b=[z3;0;0;0];  else; H3_b=[0;0;0;z3];  end
    if jtype1(4)==1; H4_b=[z4;0;0;0];  else; H4_b=[0;0;0;z4];  end
    if jtype1(5)==1; H5_b=[z5;0;0;0];  else; H5_b=[0;0;0;z5];  end
    if jtype1(6)==1; H6_b=[z6;0;0;0];  else; H6_b=[0;0;0;z6];  end
    H_buyuk1 = [H1_b,Z61,Z61,Z61,Z61,Z61;
                Z61,H2_b,Z61,Z61,Z61,Z61;
                Z61,Z61,H3_b,Z61,Z61,Z61;
                Z61,Z61,Z61,H4_b,Z61,Z61;
                Z61,Z61,Z61,Z61,H5_b,Z61;
                Z61,Z61,Z61,Z61,Z61,H6_b];

    %% PHI MATRİSLERİ — ROBOT 1 
    r1_1=p1-pb1;   r2_1=p2-p1;   r3_1=p3-p2;
    r4_1=p4-p3;   r5_1=p5-p4;   r6_1=pe1-p5;
    rb_1=pb1-Base1;

    r1_1s=[0,-r1_1(3),r1_1(2);r1_1(3),0,-r1_1(1);-r1_1(2),r1_1(1),0]';
    r2_1s=[0,-r2_1(3),r2_1(2);r2_1(3),0,-r2_1(1);-r2_1(2),r2_1(1),0]';
    r3_1s=[0,-r3_1(3),r3_1(2);r3_1(3),0,-r3_1(1);-r3_1(2),r3_1(1),0]';
    r4_1s=[0,-r4_1(3),r4_1(2);r4_1(3),0,-r4_1(1);-r4_1(2),r4_1(1),0]';
    r5_1s=[0,-r5_1(3),r5_1(2);r5_1(3),0,-r5_1(1);-r5_1(2),r5_1(1),0]';
    r6_1s=[0,-r6_1(3),r6_1(2);r6_1(3),0,-r6_1(1);-r6_1(2),r6_1(1),0]';
    rb_1s=[0,-rb_1(3),rb_1(2);rb_1(3),0,-rb_1(1);-rb_1(2),rb_1(1),0]';

    phi1_21=[I3,Z3;r1_1s,I3]; phi1_32=[I3,Z3;r2_1s,I3]; phi1_43=[I3,Z3;r3_1s,I3];
    phi1_54=[I3,Z3;r4_1s,I3]; phi1_65=[I3,Z3;r5_1s,I3]; phi1_tip=[I3,Z3;r6_1s,I3];
    phi1_b1=[I3,Z3;rb_1s,I3];

    phi1_31=phi1_32*phi1_21;
    phi1_41=phi1_43*phi1_31; phi1_42=phi1_43*phi1_32;
    phi1_51=phi1_54*phi1_41; phi1_52=phi1_54*phi1_42; phi1_53=phi1_54*phi1_43;
    phi1_61=phi1_65*phi1_51; phi1_62=phi1_65*phi1_52; phi1_63=phi1_65*phi1_53; phi1_64=phi1_65*phi1_54;

    Phi_buyuk1 = [I6,       Z6,       Z6,       Z6,       Z6,       Z6;
                  phi1_21,  I6,       Z6,       Z6,       Z6,       Z6;
                  phi1_31,  phi1_32,  I6,       Z6,       Z6,       Z6;
                  phi1_41,  phi1_42,  phi1_43,  I6,       Z6,       Z6;
                  phi1_51,  phi1_52,  phi1_53,  phi1_54,  I6,       Z6;
                  phi1_61,  phi1_62,  phi1_63,  phi1_64,  phi1_65,  I6];

    Phi_tb1 = phi1_tip * phi1_61 * phi1_b1;
    J1 = phi1_tip * Phi_buyuk1(31:36,:) * H_buyuk1;

    %% H MATRİSİ — ROBOT 2
    if jtype2(1)==1; H1_b=[z1b;0;0;0]; else; H1_b=[0;0;0;z1b]; end
    if jtype2(2)==1; H2_b=[z2b;0;0;0]; else; H2_b=[0;0;0;z2b]; end
    if jtype2(3)==1; H3_b=[z3b;0;0;0]; else; H3_b=[0;0;0;z3b]; end
    if jtype2(4)==1; H4_b=[z4b;0;0;0]; else; H4_b=[0;0;0;z4b]; end
    if jtype2(5)==1; H5_b=[z5b;0;0;0]; else; H5_b=[0;0;0;z5b]; end
    if jtype2(6)==1; H6_b=[z6b;0;0;0]; else; H6_b=[0;0;0;z6b]; end
    H_buyuk2 = [H1_b,Z61,Z61,Z61,Z61,Z61;
                Z61,H2_b,Z61,Z61,Z61,Z61;
                Z61,Z61,H3_b,Z61,Z61,Z61;
                Z61,Z61,Z61,H4_b,Z61,Z61;
                Z61,Z61,Z61,Z61,H5_b,Z61;
                Z61,Z61,Z61,Z61,Z61,H6_b];

    %% PHI MATRİSLERİ ROBOT 2 
    r1_2=p1b-pb2;  r2_2=p2b-p1b;  r3_2=p3b-p2b;
    r4_2=p4b-p3b;  r5_2=p5b-p4b;  r6_2=pe2-p5b;
    rb_2=pb2-Base2;

    r1_2s=[0,-r1_2(3),r1_2(2);r1_2(3),0,-r1_2(1);-r1_2(2),r1_2(1),0]';
    r2_2s=[0,-r2_2(3),r2_2(2);r2_2(3),0,-r2_2(1);-r2_2(2),r2_2(1),0]';
    r3_2s=[0,-r3_2(3),r3_2(2);r3_2(3),0,-r3_2(1);-r3_2(2),r3_2(1),0]';
    r4_2s=[0,-r4_2(3),r4_2(2);r4_2(3),0,-r4_2(1);-r4_2(2),r4_2(1),0]';
    r5_2s=[0,-r5_2(3),r5_2(2);r5_2(3),0,-r5_2(1);-r5_2(2),r5_2(1),0]';
    r6_2s=[0,-r6_2(3),r6_2(2);r6_2(3),0,-r6_2(1);-r6_2(2),r6_2(1),0]';
    rb_2s=[0,-rb_2(3),rb_2(2);rb_2(3),0,-rb_2(1);-rb_2(2),rb_2(1),0]';

    phi2_21=[I3,Z3;r1_2s,I3]; phi2_32=[I3,Z3;r2_2s,I3]; phi2_43=[I3,Z3;r3_2s,I3];
    phi2_54=[I3,Z3;r4_2s,I3]; phi2_65=[I3,Z3;r5_2s,I3]; phi2_tip=[I3,Z3;r6_2s,I3];
    phi2_b2=[I3,Z3;rb_2s,I3];

    phi2_31=phi2_32*phi2_21;
    phi2_41=phi2_43*phi2_31; phi2_42=phi2_43*phi2_32;
    phi2_51=phi2_54*phi2_41; phi2_52=phi2_54*phi2_42; phi2_53=phi2_54*phi2_43;
    phi2_61=phi2_65*phi2_51; phi2_62=phi2_65*phi2_52; phi2_63=phi2_65*phi2_53; phi2_64=phi2_65*phi2_54;

    Phi_buyuk2 = [I6,       Z6,       Z6,       Z6,       Z6,       Z6;
                  phi2_21,  I6,       Z6,       Z6,       Z6,       Z6;
                  phi2_31,  phi2_32,  I6,       Z6,       Z6,       Z6;
                  phi2_41,  phi2_42,  phi2_43,  I6,       Z6,       Z6;
                  phi2_51,  phi2_52,  phi2_53,  phi2_54,  I6,       Z6;
                  phi2_61,  phi2_62,  phi2_63,  phi2_64,  phi2_65,  I6];

    Phi_tb2 = phi2_tip * phi2_61 * phi2_b2;
    J2 = phi2_tip * Phi_buyuk2(31:36,:) * H_buyuk2;

   
    
    Vc  = Vc_fonk(t);
    Vt1 = Phi_tc1 * Vc;
    Vt2 = Phi_tc2 * Vc;
    dq1 = pinv(J1) * (Vt1 - Phi_tb1 * V_b);
    dq2 = pinv(J2) * (Vt2 - Phi_tb2 * V_b);

    q1_1=q1_1+dq1(1)*dt; q2_1=q2_1+dq1(2)*dt; q3_1=q3_1+dq1(3)*dt;
    q4_1=q4_1+dq1(4)*dt; q5_1=q5_1+dq1(5)*dt; q6_1=q6_1+dq1(6)*dt;
    q1_2=q1_2+dq2(1)*dt; q2_2=q2_2+dq2(2)*dt; q3_2=q3_2+dq2(3)*dt;
    q4_2=q4_2+dq2(4)*dt; q5_2=q5_2+dq2(5)*dt; q6_2=q6_2+dq2(6)*dt;

    
    
    P1=[pb1,p1,p2,p3,p4,p5,pe1];
    P2=[pb2,p1b,p2b,p3b,p4b,p5b,pe2];

    set(h_link1,'XData',P1(1,:),'YData',P1(2,:));
    set(h_link2,'XData',P2(1,:),'YData',P2(2,:));

    pts1=[pb1,p1,p2,p3,p4,p5];
    pts2=[pb2,p1b,p2b,p3b,p4b,p5b];
    for k=1:6
        set(hj1(k),'XData',pts1(1,k),'YData',pts1(2,k));
        set(hj2(k),'XData',pts2(1,k),'YData',pts2(2,k));
    end

    set(h_ee1,'XData',pe1(1),'YData',pe1(2));
    set(h_ee2,'XData',pe2(1),'YData',pe2(2));
    set(h_Pc, 'XData',Pc(1), 'YData',Pc(2));

    iz1_x(end+1)=pe1(1); iz1_y(end+1)=pe1(2);
    iz2_x(end+1)=pe2(1); iz2_y(end+1)=pe2(2);
    set(h_iz1,'XData',iz1_x,'YData',iz1_y);
    set(h_iz2,'XData',iz2_x,'YData',iz2_y);

    drawnow;
    while toc < t+dt, end
    t=t+dt;
end