function tri_clean = removeLongEdges(dt, tri, maxEdge)
    % removeLongEdges
    %   根据阈值 maxEdge，删除所有含有“过长边”的三角形，返回剩余三角形列表。
    %
    %   dt : delaunayTriangulation or (points) 
    %   tri: Mx3 connectivity list
    %   maxEdge: 标准(边长度超过此值 -> 删除该三角形)

    pts = dt.Points;
    nTri = size(tri,1);

    keepMask = true(nTri,1);

    for i = 1:nTri
        tvidx = tri(i,:);  % 三角形顶点索引, e.g. [p1, p2, p3]
        p123   = pts(tvidx, :);  % 对应三角形3个顶点坐标 (3x2)

        % 计算三边长度
        dist12 = norm(p123(1,:) - p123(2,:));
        dist23 = norm(p123(2,:) - p123(3,:));
        dist31 = norm(p123(3,:) - p123(1,:));

        % 如果任意边超过阈值, 则丢弃该三角形
        if (dist12 > maxEdge) || (dist23 > maxEdge) || (dist31 > maxEdge)
            keepMask(i) = false;
        end
    end

    tri_clean = tri(keepMask, :);
end