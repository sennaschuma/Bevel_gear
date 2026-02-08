%T,temperature, v,shear velocity,
r=tand(38+6)+cotd(38);
v=345;%vw*1.1
T=300;
tu=0.04;
tao=0.577*(140+220*((r/sqrt(3))^0.46))*(1-0.129*log(v*1000/60/0.2/0.01)+0.013*log((v*1000/60/0.2/0.01))^2)*(1-((T-25)/(607-25)));
ls=tu/sind(38);
Fs=tao*2*ls*5;
R=Fs/cosd(8+38+6);
Fw=R*cosd(8+6);Ft=R*sind(8+6);
disp(tao)
disp(Fw)
disp(Ft)