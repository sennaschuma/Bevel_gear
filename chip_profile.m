%% ucg calculation
% move cutter_center to origin
M1 = makehgtform('translate',[-cutter_center(1),-cutter_center(2),-cutter_center(3)]);
cuttero=(M1*[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1), ones(size(reshape(cutter.X,[],1),1),1)]')';
gear_aft=(M1*[reshape(XW_aft,[],1),reshape(gear.aY,[],1),reshape(gear.aZ,[],1), ones(size(reshape(XW_aft,[],1),1),1)]')';
gear_bef=(M1*[reshape(XW_bef,[],1),reshape(gear.cY,[],1),reshape(gear.cZ,[],1), ones(size(reshape(XW_bef,[],1),1),1)]')';
gear_aft=gear_aft(1:(end-1), 1:(end-1));
gear_bef=gear_bef(1:(end-1), 1:(end-1));
cuttero=cuttero(1:(end-1), 1:(end-1));

figure(2)
plot3(cuttero(:,1),cuttero(:,2),cuttero(:,3)); hold on
plot3(gear_aft(:,1),gear_aft(:,2),gear_aft(:,3),'b.');
plot3(gear_bef(:,1),gear_bef(:,2),gear_bef(:,3),'r.');
axis equal;view(90,50);grid on
xlabel('x'),ylabel('y');zlabel('z');hold off



% tangent vector along the cutter edge, radial direcion
[thetac,rhoc]=cart2pol(cuttero(:,1),cuttero(:,2));
% remesh the cutter, 0.5 deg -> 0.05 deg
thetacr=min(thetac):gear.meshresotheta:max(thetac);
rhocr=min(rhoc):0.1:max(rhoc);
[thetacr,rhocr]=meshgrid(thetacr,rhocr);
zc=griddata(thetac,rhoc,cuttero(:,3),thetacr,rhocr);
cpoints = [reshape(thetacr,[],1), reshape(rhocr,[],1), reshape(zc,[],1)];
%     cpoints = [thetac, rhoc, cuttero(:,3)];

% Sort the points by theta to find neighbors easily
cpoints_sorted=unique(round(cpoints,4),'rows');
cpoints_sorted = sortrows(cpoints_sorted, 2); % Sort by rho
cpoints_sorted = cpoints_sorted(2:end,:);
[cart1,cart2] = pol2cart(cpoints_sorted(:,1),cpoints_sorted(:,2));
cpoints_cart=[cart1,cart2,cpoints_sorted(:,3)];
tancp=zeros(size(cpoints_sorted,1)-1,size(cpoints_sorted,2));
for i=1:length(cpoints_sorted)-1
    if cpoints_sorted(i,2)==cpoints_sorted(i+1,2)
        tancp(i,1)=cpoints_cart(i+1,1)-cpoints_cart(i,1);
        tancp(i,2)=cpoints_cart(i+1,2)-cpoints_cart(i,2);
        tancp(i,3)=cpoints_cart(i+1,3)-cpoints_cart(i,3);
    else
        tancp(i,:)=[0, 0, 0];
    end
end
tancp_norm=tancp./sqrt(tancp(:,1).^2+tancp(:,2).^2+tancp(:,3).^2);


figure(5)
%     plot3(cpoints_sorted(:,1),cpoints_sorted(:,2),cpoints_sorted(:,3),'b.')
%     hold on
%     h1=quiver3(cpoints_cart(1:end-1,1), cpoints_cart(1:end-1,2),cpoints_cart(1:end-1,3),...
%         tancp_norm(:,1),tancp_norm(:,2),tancp_norm(:,3),'b'); % Red tangent vectors
%     set(h1,'AutoScale','on', 'AutoScaleFactor', 2)
hold on 
%     surf(XW_aft,gear.aY,gear.aZ);shading interp;
%     plot3(XW_aft,gear.aY,gear.aZ,'b.');
plot3(gear_aft(:,1),gear_aft(:,2),gear_aft(:,3),'r.');
hold off
xlabel('X');
ylabel('Y');
zlabel('Z');
%     axis([10 40 35 50 0 15])
%     xlim([10 40]);ylim([35 50]);zlim([0 10]);
grid on;
title('Point Cloud with Tangent Vectors of cutter and UCG');
% cutting direction defined
%% align chip to cutter rake face
%% aft chip
% index by evert theta

[thetagaf,rhogaf]=cart2pol(gear_aft(:,1),gear_aft(:,2));
gear_aftp=[thetagaf,rhogaf,gear_aft(:,3)];
gear_aftp=sortrows(gear_aftp,1);
gear_aftpx=gear_aftp(:,1);gear_aftpy=gear_aftp(:,2);gear_aftpz=gear_aftp(:,3);
gear_aftp=[gear_aftpx(~isnan(gear_aftpx)),gear_aftpy(~isnan(gear_aftpy)),gear_aftpz(~isnan(gear_aftpz))];

% remesh
thetarangeaf=min(gear_aftp(:,1)):gear.meshresotheta:max(gear_aftp(:,1)); % 0.05 deg
rhorangeaf=min(gear_aftp(:,2)):gear.meshresorho/10:max(gear_aftp(:,2)); % res 0.1mm
[thetagafr,rhogafr]=meshgrid(thetarangeaf,rhorangeaf);
zafr=griddata(gear_aftp(:,1),gear_aftp(:,2),gear_aftp(:,3),thetagafr,rhogafr);

[xafr,yafr]=pol2cart(thetagafr,rhogafr);

grepointsaf=[reshape(xafr,[],1),reshape(yafr,[],1),reshape(zafr,[],1)];
gear_aft=gear_aft(~isnan(gear_aft(:,1)),:);

% define boundary of gear_aft
bdaft=boundary_delaunay(gear_aft);

% pgon = polyshape(bdaft(:,1),bdaft(:,2));   % 生成多边形对象
% pgon_simplified = simplify(pgon);  % 自动简化，去除多余顶点等
% bdaft=pgon_simplified.Vertices;

insideaf=inpolygon(grepointsaf(:,1),grepointsaf(:,2),bdaft(:,1),bdaft(:,2));
ptaft=grepointsaf(insideaf,:);
% k1=boundary(gear_aft(:,1),gear_aft(:,2),0.1);
% 
% [insideaf,onaf]=inpolygon(grepointsaf(:,1),grepointsaf(:,2),gear_aft(k1,1),gear_aft(k1,2));
% 
% ptaft=[grepointsaf(insideaf,:); grepointsaf(onaf,:)];
tic
%% bef chip
% index by evert theta
[thetagbe,rhogbe]=cart2pol(gear_bef(:,1),gear_bef(:,2));
gear_befp=[thetagbe,rhogbe,gear_bef(:,3)];
gear_befp=sortrows(gear_befp,1);
gear_befpx=gear_befp(:,1);gear_befpy=gear_befp(:,2);gear_befpz=gear_befp(:,3);
gear_befp=[gear_befpx(~isnan(gear_befpx)),gear_befpy(~isnan(gear_befpy)),gear_befpz(~isnan(gear_befpz))];

% remesh chip (align with cutter)
thetarangebe=min(gear_befp(:,1)):gear.meshresotheta:max(gear_befp(:,1));% 0.05 deg
rhorangebe=min(gear_befp(:,2)):gear.meshresorho/10:max(gear_befp(:,2)); % res 0.1 mm
[thetagber,rhogber]=meshgrid(thetarangebe,rhorangebe);
zber=griddata(gear_befp(:,1),gear_befp(:,2),gear_befp(:,3),thetagber,rhogber);
[xber,yber]=pol2cart(thetagber,rhogber);

grepointsbe=[reshape(xber,[],1),reshape(yber,[],1),reshape(zber,[],1)];
gear_bef=gear_bef(~isnan(gear_bef(:,1)),:);

% define boundary of gear_bef
% k2=boundary(gear_bef(:,1),gear_bef(:,2),0.1); % shrink factor 0~1, 1 compact boundary
bdbef=boundary_delaunay(gear_bef);
% pgon = polyshape(bdbef(:,1),bdbef(:,2));   % 生成多边形对象

% insidebe=isinterior(pgon,grepointsbe(:,1),grepointsbe(:,2));

insidebe=inpolygon(grepointsbe(:,1),grepointsbe(:,2),bdbef(:,1),bdbef(:,2));
ptbef=grepointsbe(insidebe,:);
% [insidebe,onbe]=inpolygon(grepointsbe(:,1),grepointsbe(:,2),gear_bef(k2,1),gear_bef(k2,2));
% ptbef=[grepointsbe(boundaryIndices,:)];
% ptbef=[grepointsbe(insidebe,:); grepointsbe(onbe,:)];
toc

figure(6)
plot(bdbef(:,1),bdbef(:,2),'b.');hold on
plot3(ptbef(:,1),ptbef(:,2),ptbef(:,3),'k.');
axis equal;hold off


figure(7)

plot3(ptaft(:,1),ptaft(:,2),ptaft(:,3),'b.');
hold on
 plot3(ptbef(:,1),ptbef(:,2),ptbef(:,3),'k.');
%     plot3(gear_bef(:,1),gear_bef(:,2),gear_bef(:,3),'b.');
hold off
xlabel('X');
ylabel('Y');
zlabel('Z');axis equal



[t1,r1]=cart2pol(ptaft(:,1),ptaft(:,2));
[t2,r2]=cart2pol(ptbef(:,1),ptbef(:,2));
% sort by theta
ptaftp=sortrows([round(t1,3),r1,ptaft(:,3)]); %?
ptbefp=sortrows([round(t2,3),r2,ptbef(:,3)]); 
ct=sortrows([round(cpoints_sorted(:,1),3),cpoints_sorted(:,2),cpoints_sorted(:,3)]);
% remove unnecessary cutter part
ct=ct(ct(:,3)<10,:);


%% make cutter and chip on the same theta plane


% restrict cutter among the same theta with chip
[ismatch1, indexa1]=ismember(ct(:,1),ptaftp(:,1));
[ismatch2, indexa2]=ismember(ct(:,1),ptbefp(:,1));
indt1=find(ismatch1);
indt2=find(ismatch2);


%     [ctt,ctr]=pol2cart(ct(indt1,1),ct(indt1,2));
%     ctc=[ctt,ctr,ct(indt1,3)];
[ctt,ctr]=pol2cart(ct(indt2,1),ct(indt2,2));% not so much different
ctc=[ctt,ctr,ct(indt2,3)];



% pol to cart
[ptaftt,ptaftr]=pol2cart(ptaftp(:,1),ptaftp(:,2));
ptaftc=[ptaftt,ptaftr,ptaftp(:,3)];
[ptbeft,ptbefr]=pol2cart(ptbefp(:,1),ptbefp(:,2));
ptbefc=[ptbeft,ptbefr,ptbefp(:,3)];


% use runindex function to find the element with the same theta
[~,rtem]=runindex(ptaftp(:,1));
[~,rtec]=runindex(ptbefp(:,1));
[~,rtet]=runindex(ct(indt2,1));

% ans=ptaftp(rtem(279,2)+1:rtem(280,2),:);
[Da,Ia]=pdist2(ptbefp(rtem(279,2)+1:rtem(280,2),:),ptaftp(rtem(279,2)+1:rtem(280,2),:),'euclidean','smallest',1);

% insert nan to discontinuous ucg
%     for i=2:length(rtem)
%         for j=rtem(i-1,2):rtem(i,2)
%             if abs(ptaftp(j+1,3)-ptaftp(j,3))>1
%                 ptaftpm(:,end+1:9)=missing;
%             else
%                 ptaftpm()=ptaftp(); 

% prepare the space
ptaftc_sec=NaN(max(rtem(:,3)),length(rtem)*3);
ptbefc_sec=NaN(max(rtec(:,3)),length(rtec)*3);
ctc_sec=NaN(max(rtet(:,3)),length(rtet)*3);
%ptaftc_sec include the chip points at every theta
for i=1:length(rtem)
    ptaftc_sec(1:rtem(i,3),(3*(i-1)+1):(3*(i-1)+3))=ptaftc(rtem(i,2):(rtem(i,2)+rtem(i,3)-1),:);
end
%ptbefc_sec include the chip points at every theta
for i=1:length(rtec)
    ptbefc_sec(1:rtec(i,3),(3*(i-1)+1):(3*(i-1)+3))=ptbefc(rtec(i,2):(rtec(i,2)+rtec(i,3)-1),:);
end
%ctc_sec include the cutter points at every theta
for i=1:length(rtet)
    ctc_sec(1:rtet(i,3),(3*(i-1)+1):(3*(i-1)+3))=ctc(rtet(i,2):(rtet(i,2)+rtet(i,3)-1),:);
end

% %ptaftc_sec include the chip points at every theta
% for i=1:length(rtem)
%     ptaftp_sec(1:rtem(i,3),(3*(i-1)+1):(3*(i-1)+3))=ptaftp(rtem(i,2):(rtem(i,2)+rtem(i,3)-1),:);
% end
% %ptbefc_sec include the chip points at every theta
% for i=1:length(rtec)
%     ptbefp_sec(1:rtec(i,3),(3*(i-1)+1):(3*(i-1)+3))=ptbefp(rtec(i,2):(rtec(i,2)+rtec(i,3)-1),:);
% end
% %ctc_sec include the cutter points at every theta
% for i=1:length(rtet)
%     ctp_sec(1:rtet(i,3),(3*(i-1)+1):(3*(i-1)+3))=ct(rtet(i,2):(rtet(i,2)+rtet(i,3)-1),:);
% end

% calculate the tool-chip contact surface (one segment)
%     [xyal,xybase,dist,area]=cal_distance(sqrt(ptbefc_sec(:,28).^2+ptbefc_sec(:,29).^2),ptbefc_sec(:,30),...
%         sqrt(ptaftc_sec(:,28).^2+ptaftc_sec(:,29).^2),ptaftc_sec(:,30));% xy to r

% [D,I]=pdist2(ptbefc_sec(:,28:30),ptaftc_sec(:,28:30),'euclidean','smallest',1);


figure(8)

plot3(ptaftc(:,1),ptaftc(:,2),ptaftc(:,3),'b.');
hold on
plot3(ctc(:,1),ctc(:,2),ctc(:,3),'r.');
 plot3(ptbefc(:,1),ptbefc(:,2),ptbefc(:,3),'k.');
%     plot3(gear_bef(:,1),gear_bef(:,2),gear_bef(:,3),'b.');
hold off
xlabel('X');
ylabel('Y');
zlabel('Z');axis equal


%% pick section
m=size(ptbefc_sec,2); % column Nx3 
figure(9)
plot3(ptbefc_sec(:,m/3-3),ptbefc_sec(:,m/3-2),ptbefc_sec(:,m/3-1),'r.')% 3的倍数
%     plot3(ptbef(:,1),ptbef(:,2),ptbef(:,3),'m.');
hold on
plot3(ptaftc_sec(:,m/3-3),ptaftc_sec(:,m/3-2),ptaftc_sec(:,m/3-1),'b.')
plot3(ctc_sec(:,m/3-3),ctc_sec(:,m/3-2),ctc_sec(:,m/3-1),'k-');

topb=10*ones(length(ctc_sec(:,m/3-3)),1);
for i = 1:length(ctc_sec(:,m/3-3)) - 1
% Create a quadrilateral connecting two points from each curve
fill3( ...
    [ctc_sec(i, m/3-3), ctc_sec(i+1, m/3-3), ctc_sec(i+1, m/3-3), ctc_sec(i, m/3-3)], ...
    [ctc_sec(i, m/3-2), ctc_sec(i+1, m/3-2), ctc_sec(i+1, m/3-2), ctc_sec(i, m/3-2)], ...
    [ctc_sec(i, m/3-1), ctc_sec(i+1, m/3-1), topb(i+1), topb(i)], ...
      [0.7 0.7 0.7],  'EdgeColor', 'none');
end
% contact area shown by fill the area between two curves
for i = 1:length(ptaftc_sec(:,m/3-3)) - 1
% Create a quadrilateral connecting two points from each curve
fill3( ...
    [ptbefc_sec(i, m/3-3), ptbefc_sec(i+1, m/3-3), ptaftc_sec(i+1, m/3-3), ptaftc_sec(i, m/3-3)], ...
    [ptbefc_sec(i, m/3-2), ptbefc_sec(i+1, m/3-2), ptaftc_sec(i+1, m/3-2), ptaftc_sec(i, m/3-2)], ...
    [ptbefc_sec(i, m/3-1), ptbefc_sec(i+1, m/3-1), ptaftc_sec(i+1, m/3-1), ptaftc_sec(i, m/3-1)], ...
    'm',  'EdgeColor', 'none');% transparency, add FaceAlpha
end
%     fill3(ctc_sec(:,28),ctc_sec(:,29),ctc_sec(:,30),'r', 'FaceAlpha', 0.3, 'EdgeColor', 'none')
hold off
xlabel('X');
ylabel('Y');
zlabel('Z');axis equal
legend('(n-1)th pass cut','nth pass cut','cutting edge')    

% uncut chip thickness tu;
% [D,I]=pdist2(ptbefc_sec(:,m/3-2:m/3),ptaftc_sec(:,m/3-2:m/3),'euclidean','smallest',1);
% [D,I]=pdist2(ptbefc_sec(:,279-2:279),ptaftc_sec(:,279-2:279),'euclidean','smallest',1);

% short name
s=ptaftc_sec(:,m/3-3:m/3-1);
sb=ptbefc_sec(:,m/3-3:m/3-1);
cs=ctc_sec(:,m/3-3:m/3-1);
% sx=s(:,1);sy=s(:,2);sz=s(:,3);sbx=sb(:,1);sby=sb(:,2);sbz=sb(:,3);
% sx=sx(~isnan(sx));sy=sy(~isnan(sx));sz=sz(~isnan(sx));
% ind=sx>40&sz<31;
% ind2=sb(:,1)>40&sb(:,3)<31;
% sn=[sx(~ind),sy(~ind),sz(~ind)];sb=[sbx(~ind2),sby(~ind2),sbz(~ind2)];

figure(10)
% contour(cpx,cpy,pnr,20);
% hold on;
% plot(sqrt(s(:,1).^2+s(:,2).^2),s(:,3))
plot3(s(:,1),s(:,2),s(:,3),'b.');hold on;
plot3(sb(:,1),sb(:,2),sb(:,3),'k.');
plot3(cs(:,1),cs(:,2),cs(:,3))
hold off;
axis equal;
























%     % normal vector of cutter(in contact zone)
%     cutter_pc=[reshape(XW_aft(~isnan(XW_aft)),[],1),  reshape(gear.aY(~isnan(gear.aY)),[],1),reshape(gear.aZ(~isnan(gear.aZ)),[],1)];
%     nc=size(cutter_pc,1);
%     % initialize matrix to store tangent vector
%     tangent_vectors=zeros(nc,3);
%     % calculate tangent vector using central difference
%     for i=2: nc-1
%         % forward difference for approximation
%         tangent_vectors(i,:)=cutter_pc(i+1,:)-cutter_pc(i-1,:);
%     end
%     % normalize vector
%     tangent_vectors_normalized=tangent_vectors./norm(tangent_vectors);
%     
%     figure(2)
%     hold on
%     quiver3(cutter_pc(:,1), cutter_pc(:,2), cutter_pc(:,3), ...
%     tangent_vectors_normalized(:,1), tangent_vectors_normalized(:,2), tangent_vectors_normalized(:,3), 1.5, 'r');
%     
%     axis equal;view(90,50);grid on
%     xlabel('x'),ylabel('y');zlabel('z');hold off


%     % tilt 
%     [gearXnn,gearYnn,gearZnn]=mroty(gearXnn,gearYnn,gearZnn,-rad2deg(machineset.tiltangle));
%     [XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,-rad2deg(machineset.tiltangle));
%     [DX,gear.bY,gear.bZ]=mroty(DX,gear.bY,gear.bZ,-rad2deg(machineset.tiltangle));
%     
%     figure(1)
%     contour3(gearXnn,gearYnn,gearZnn,20,'color','k','linewidth',0.5)
%     hold on
%     surf(XW_aft,gear.aY,gear.aZ,'EdgeColor','none','FaceColor','b');
%     contour3(XW_aft,gear.aY,gear.aZ,20,'color','b','linewidth',1);
%     hold off
%     axis equal;view(90,50);grid on
%     xlabel('x'),ylabel('y');zlabel('z');
% 
%     
%     figure(2)
% 
%     surf(gear.bY,gear.bZ,DX);
%     shading interp;
%     axis equal;grid on;colormap jet
%     xlabel('x'),ylabel('y');zlabel('z');
%     view([0,90])
%     k = boundary(reshape(gearXnn,[],1),reshape(gearYnn,[],1),reshape(gearZnn,[],1));
% 
%     plot3(x(k),y(k));



%     filename=sprintf('./cutting_chip/12_%d.png',i);
%     saveas(gcf,filename);
%     F=getframe(gcf);
%     frame = F ;    
%     writeVideo(writerObj, frame);
%     close all;

% end
%     close(writerObj);

%     %%plot
%     hold on;
% %     surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','r','FaceAlpha',0.5);
%     contour3(gear.X,gear.Y,gear.Z,20,'Color','g');
%     xlabel('x');ylabel('y');zlabel('z');
%     view([90 50]);
%     axis equal;
%     hold off;