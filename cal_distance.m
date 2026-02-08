%% calculate distance between two curves
% xybase: start point on one curve
% xyal: intersection point to another point;
function [xyal,xybase,dist,area]=cal_distance(x1,y1,x2,y2)
    xyal=[];
    dist=[];
    xybase=[];
    area=[];
    n=size(x1,1);
    % reduce mesh
    sp=round(n/100);
    for ix=1:sp:n-1
        x0=x2(ix);
        y0=y2(ix);   

        %tangent vector
        dx=diff(x2(ix:ix+1));
        dy=diff(y2(ix:ix+1));
        % dx=diff(x2(ix:ix+1));
%         yv=-dx/dy*(xv-x0)+y0;

        %normal vector
        xv=[-1/dx 1/dx]*50+x0;
        yv=[1/dy -1/dy]*50+y0;
        [xi,yi]=polyxpoly(xv,yv,x1,y1,'unique');
        if size(xi,1)==1
            xi=xi;yi=yi;dx=dx;dy=dy;
        else
            idx=find(abs(xi-x0)==min(abs(xi-x0)));
            xi=xi(idx);
            yi=yi(idx);
            
        end
%         if isnan(xi)
%             xybase=[xybase];
%         else
        xybase=[xybase;x0,y0];
        xyal=[xyal;xi yi];
        dist=[dist;sqrt((xi-x0).^2+(yi-y0).^2)];
        area=[area;sqrt(dx.^2+dy.^2).*sqrt((xi-x0).^2+(yi-y0).^2)];%not dx and dy

    end

end