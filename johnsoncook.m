function cut=johnsoncook(cut,tool)
% tau - shear stress
% ga - shear strain
ga=cos(tool.rakeangle)./(sin(cut.shearanglead).*cos(cut.shearanglead-tool.rakeangle));
% gad - shear strain rate
gad=cut.velocity.*ga/cut.deltax;
% temp -temperature at shear band
cut.temp=cut.temproom+0.98/(cut.density*10^3*cut.specificheat*10^3)*...
    (cut.density*10^3*(cut.velocity.*sin(cut.shearanglead)).^2.*ga.^2/2+cut.shearstressexit*10^6*ga);

jcpara=[498,895.69,0.0115,0.7702,0.6368];
temp0=20;
tempm=1400;
gad0=1e-3;
% the function
sigma=(jcpara(1)+jcpara(2)*ga.^jcpara(5)).*(1+jcpara(3)*log(gad/gad0)).*(1-((cut.temp-temp0)./(tempm-cut.temp))).^(jcpara(4));
% tensile to shear
tau=sigma/sqrt(3);
cut.shearyieldstressad=tau;
cut.shearstrain=ga;
cut.shearstrainrate=gad;
end