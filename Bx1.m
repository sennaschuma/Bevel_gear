% workpiece shear heat
% chip shear
% chip combined
a=0:0.1:0.7;b=zeros(1,8);
r=[];t=[];
for i=1:length(a)
    s=a(i);
    for j=1:length(b)
        v=b(j);
        r(i,j)=equ5(s,v);
        t(i,j)=integ1(s,v);
    end
end
disp(r);
disp(t);
plot(a,r,'-or')
hold on
plot(a,t,'-ob')
xlabel('li')
ylabel('temperature')
legend('chip','tool')


%chip
function y=equ5(x,z)
syms l;
 
q1=besselk(0, 23.8*((x-l).^2+z.^2).^0.5);
q2=besselk(0, 23.8*((x-l).^2+(0.48-z).^2).^0.5);
f1=@(l) 59.4*(exp(-23.8*(x-l))).*(q1+q2);
f11=@(l) 59.4/0.35*l.*(exp(-23.8*(x-l))).*(q1+q2);
fp1=vpaintegral(f1,l,[0.35 0.71]);
fp11=vpaintegral(f11,l,[0 0.35]);

%m=0.24
f2=@(l) 59.4*((l./0.71).^0.24).*exp(-23.8*(x-l)).*(q1+q2);
f22=@(l) 59.4/0.35*l.*((l./0.71).^0.24).*exp(-23.8*(x-l)).*(q1+q2);
%p2=int(f2,l,[0 0.1209]);
fp2=vpaintegral(f2,l,[0.35 0.71]);
fp22=vpaintegral(f22,l,[0 0.35]);

%k=15
f3=@(l) 59.4*((l./0.71).^15).*exp(-23.8*(x-l)).*(q1+q2);
f33=@(l) 59.4/0.35*l.*((l./0.71).^15).*exp(-23.8*(x-l)).*(q1+q2);
%p3=int(f3,l,[0 0.1209]);
fp3=vpaintegral(f3,l,[0.35 0.71]);
fp33=vpaintegral(f33,l,[0 0.35]);

%chip_shear cos(38.1-(-6.5))=0.71,sin(38.1-(-6.5))=0.7, Ls=0.32
q3=besselk(0, 23.8.*((x-0.32+0.7*l).^2+(z-0.71*l).^2).^0.5);
q4=besselk(0, 23.8.*((x-0.32+0.7*l).^2+(0.48-z-0.71*l).^2).^0.5);
f4=@(l) (exp(-23.8.*(x-0.32+0.7*l))).*(q3+q4);
fp4=vpaintegral(f4,l,[0 0.32]);

%Bchip-dB=0.27, dB=0.33
y=0.27*(fp1+fp11)+0.66*(fp2+fp22)+0.66*(fp3+fp33)+639*fp4;
end


%tool
function theta=integ1(a,b)
    fun1 = @(x,y) 458/0.35*x.*(1./((a-x).^2+y.^2+b.^2).^0.5+1./((a-1.4+x).^2+y.^2+b.^2).^0.5);
    q1 = integral2(fun1,0,0.35,-1,1);
    fun11 = @(x,y) 458*(1./((a-x).^2+y.^2+b.^2).^0.5+1./((a-1.4+x).^2+y.^2+b.^2).^0.5);
    q11 = integral2(fun11,0.35,0.7,-1,1);
    fun2 = @(x,y) 458/0.35*x.*(1./((a-x).^2+y.^2+b.^2).^0.5+1./((a-1.4+x).^2+y.^2+b.^2).^0.5).*(x/0.7).^0.26;
    q2 = integral2(fun2,0,0.35,-1,1);
    fun22 = @(x,y) 458*(1./((a-x).^2+y.^2+b.^2).^0.5+1./((a-1.4+x).^2+y.^2+b.^2).^0.5).*(x/0.7).^0.26;
    q22 = integral2(fun22,0.35,0.7,-1,1);
    fun3 = @(x,y) 458/0.35*x.*(1./((a-x).^2+y.^2+b.^2).^0.5+1./((a-1.4+x).^2+y.^2+b.^2).^0.5).*(x/0.7).^15;
    q3 = integral2(fun3,0,0.35,-1,1);
    fun33 = @(x,y) 458*(1./((a-x).^2+y.^2+b.^2).^0.5+1./((a-1.4+x).^2+y.^2+b.^2).^0.5).*(x/0.7).^15;
    q33 = integral2(fun33,0.35,0.7,-1,1);
    
    fun4 = @(y,l) 0.085.*(1./((a-0.1*l-0.7).^2+y.^2+(b+l).^2).^0.5+1./((a-0.1*l-0.7).^2+y.^2+(b-l).^2).^0.5);
    q4 = integral2(fun4,-1,1,0,0.08);

    theta=0.73*(q1+q11)-0.66*(q2+q22)-0.66*(q3+q33)+3235*q4;
end