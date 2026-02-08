clc
clear
close all
x=0:0.01:0.2;
y=[];
yi=0.1;
sixcof=factorial([1 2 3 4 5 6]);
c1=0.639404;
c2=-0.0005814;
c3=0.000598;
c4=-0.000997;
c5=0.000023;
c6=-0.000168;


cradle.C=[c1 c2 c3 c4 c5 c6];
for i=1:length(x)
    xi=x(1,i);
    yi=yi+cradle.C./sixcof*[xi xi^2 xi^3 xi^4 xi^5 xi^6]';
    y(1,i)=yi;

end
plot(x,y)
xlabel('ギア角度(deg)')
ylabel('カッターの角度(deg)')