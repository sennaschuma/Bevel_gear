% workpiece shear heat
% chip shear
% chip combined
a=0:0.1:0.7;b=0:0.06:0.24;
r=[];t=[];
for i=1:length(a)
    s=a(i);
    for j=1:length(b)
        v=b(j);
        r(i,j)=equ5(s,v);
    end
end
disp(r);

[c,h]=contour(b,a,r,10,"ShowText", "On");
h.LevelList=round(h.LevelList,0);  %rounds levels to 3rd decimal place
clabel(c,h)
set(gca,'XDir','reverse')
set(gca,'YDir','reverse')
axis equal

%Ls=0.32, tu=0.2, Lc=0.71, tch=0.24
%chip fric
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
