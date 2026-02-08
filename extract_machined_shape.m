function     [gearXnn,gearYnn,gearZnn]=extract_machined_shape(gear)

%load machined gear shape

% derive the machined shape
[theta, rho]=cart2pol(gear.X,gear.Y);
[cm,cn]=size(gear.X);%gear.x,y,z have the same dimensions
rh=zeros(cm,cn);

th=zeros(cm,cn);

zh=zeros(cm,cn);

for i=1:cm
    ind=find(rho(i,:)<0.999999*(max(rho(i,:))));
    for j=1:cn
         if ind~=j
             rh(i,j) = NaN;
             th(i,j) = NaN;
             zh(i,j) = NaN;
         else 
             %rh(i,j) = rho(i,j-k); 
             rh(i,j) = rho(i,j);
             th(i,j) = theta(i,j);
             zh(i,j) = gear.Z(i,j);
         end
    end
end
[gearXn, gearYn]=pol2cart(th,rh);
gearZn=zh;
% remove uncut place
for i=1:cm
    
    for j=1:cn
        
         % if (gearXn(i,j).^2+gearYn(i,j).^2)<(21.7)^2
        % if (gearXn(i,j).^2+gearYn(i,j).^2)<(22.0)^2 && gearZn(i,j)<-2.82 % remove inner circle
        if (gearXn(i,j).^2+gearYn(i,j).^2)<(21.90)^2 && gearZn(i,j)<-2.92 % remove inner circle
             gearXnn(i,j) = NaN;
             gearYnn(i,j) = NaN;
             gearZnn(i,j) = NaN;
        % elseif (gearXn(i,j).^2+gearYn(i,j).^2)<(21.9)^2 && (gearZn(i,j)<-15.2) % remove the bottom
        elseif (gearZn(i,j)<-15) % remove the bottom
             gearXnn(i,j) = NaN;
             gearYnn(i,j) = NaN;
             gearZnn(i,j) = NaN;
         else 
             %rh(i,j) = rho(i,j-k); 
             gearXnn(i,j) = gearXn(i,j);
             gearYnn(i,j) = gearYn(i,j);
             gearZnn(i,j) = gearZn(i,j);
        end
    end
end
figure
surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5],'edgecolor','none');
hold on
surf(gearXnn,gearYnn,gearZnn,'facecolor',[1,1,0.8],'edgecolor','none');hold off;
axis equal;grid off;
% view([110,0])
view([0,0,1])
% save to transparented image
set(gcf, 'color', 'none');    
set(gca, 'color', 'none');
% export vector image
% exportgraphics(gcf,'transparent.emf',...   % since R2020a
%     'ContentType','vector',...
%     'BackgroundColor','none')
end