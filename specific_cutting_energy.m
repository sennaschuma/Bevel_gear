% specific cutting energy, calculated from measured cutting force
cutting_speed=[80, 120, 160];
cutting_dept=[0.03,0.05];
Fp=[962,720,760;680,524,804];
Fc=[442,324,320;323,285,500];
Fr=sqrt(Fp.^2+Fc.^2);
% J/mm3
qu=[Fr(1,:)./(cutting_dept(1)*5);Fr(2,:)./(cutting_dept(2)*5)]*10^-3;

figure
plot(cutting_speed,qu(1,:),'*-','LineWidth',1);
hold on
plot(cutting_speed,qu(2,:),'o-','LineWidth',1);
set(gca,'FontName','arial','fontsize',14,'linewidth',1)
xlabel('Cutting speed (m/min)')
ylabel('Specific cutting energy (J/mm^2)')
xlim([60 180])
legend('h = 0.03 mm','h = 0.05 mm')
