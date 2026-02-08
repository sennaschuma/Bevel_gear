%% roll coefficient
figure("name","Effect of roll coefficient")
plot(rad2deg(cradle.gearcutterrela(:,1)),rad2deg(cradle.gearcutterrela(:,2)),'bo');
set(gca,'linewidth',1,'fontsize',14)
xlabel('Gear angle(deg)');ylabel('Cradle angle(deg)')