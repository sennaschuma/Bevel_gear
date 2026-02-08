%% Combine effect of frictional+rubbing heat source in tool
%v=800,f=0.04
% define the area
a=0:0.1:0.7; b=0:0.05:0.2;
m=1;t=[];
for i=1:length(a)
    s=a(i);
    for j=1:length(b)
      v=b(j);
      t(i,j)=integ1(s,v);
    end
end
disp(t);
% plot
[c,h]=contour(b,a,t,10,'ShowText','on');
h.LevelList=round(h.LevelList,0);  %rounds levels to 3rd decimal place
clabel(c,h)
colorbar
set(gca,'YDir','reverse')  
axis equal

%% komanduri equation
function theta=integ1(a,b)
% frictional heat source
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
% rubbing heat source    
    fun4 = @(y,l) 0.085.*(1./((a-0.1*l-0.7).^2+y.^2+(b+l).^2).^0.5+1./((a-0.1*l-0.7).^2+y.^2+(b-l).^2).^0.5);
    q4 = integral2(fun4,-1,1,0,0.08);

    theta=0.73*(q1+q11)-0.66*(q2+q22)-0.66*(q3+q33)+3235*q4;
end