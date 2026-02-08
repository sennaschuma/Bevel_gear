function boundaryPolygonsm=boundary_delaunay(gearba)
    % 演示如何在 MATLAB 中使用 Delaunay 三角剖分获取多块分离点云的边界，
    % 并对边界曲线进行简单平滑。
    %
    % 适用于 2D 点云；若为 3D，可对感兴趣截面投影到 2D 后做类似操作，
    % 或参考其他 3D 表面重建方法。

    close all; clc;
    
    %% 1. 生成示例点云（两块分离）

    points   = [gearba(:,1) gearba(:,2) ];

    %% 2. Delaunay 三角剖分
    dt = delaunayTriangulation(points);
    tri = dt.ConnectivityList;  % M x 3 (每行一个三角形，存放顶点索引)

    
    
    %% 3. 设定“删除三角形”准则 (例如：三角形有任意边 > maxEdgeLength)
    % 这里我们定个合理阈值，比如3(仅示例)，实际应用需根据数据分布或统计分析设置, 经常改的地方！
%     maxEdgeLength = 2e-1; 
%     maxEdgeLength = 2e-1; 
    maxEdgeLength = 1.12;

    % 剔除不合格三角形
    tri_clean = removeLongEdges(dt, tri, maxEdgeLength);
    
    dt_clean  = triangulation(tri_clean, points);  
    
    %% 4. 新的三角剖分可视化
    figure('Name','Cleaned Delaunay','Color','w');
    scatter(points(:,1), points(:,2), 10, 'filled', 'MarkerFaceColor','b');
    axis equal; grid on; hold on;
    title('Delaunay without Bridges Between Clusters');

    % 用新三角形绘制
    triplot(tri_clean, points(:,1), points(:,2), 'Color','k','LineWidth',0.1);
    hold off;
    

    %% 3. 提取自由边界(外边界线段)
    fbEdges = freeBoundary(dt_clean);  % 返回 Nx2 点的索引，表示线段
    % freeBoundary(dt) 在有多块分离的情况下，会把各块外边都返回。

%     % 对应坐标
%     boundaryXY = dt_clean.Points(fbEdges, :); % (N*2) x 2 (每条边占两行)

    %% 4. 组合成多条边界多边形
    % 该函数会返回一个 cell 数组，每个 cell 是一条封闭边界的顺序顶点 (Mx2)
    boundaryPolygons = combineEdgesIntoPolygons(fbEdges, dt_clean.Points);
    boundaryPolygonsm = [boundaryPolygons{1};boundaryPolygons{2}];

    % 可视化原始边界
    figure('Name','Original Boundaries','Color','w');
    scatter(points(:,1), points(:,2), 10, 'filled', 'MarkerFaceColor','b'); hold on;
    colors = lines(numel(boundaryPolygons));  % 给不同边界用不同颜色
    for k = 1:numel(boundaryPolygons)
        poly = boundaryPolygons{k};
        plot(poly(:,1), poly(:,2), 'Color',colors(k,:), 'LineWidth',2);
        % 封闭多边形，首尾相连
        plot([poly(end,1), poly(1,1)], [poly(end,2), poly(1,2)], 'Color',colors(k,:), 'LineWidth',2);
    end
    axis equal; grid on; 
    title('Original Boundaries (raw)'); hold off;
end

%% ============ 辅助函数：组合线段为多边形 ==============

function polygons = combineEdgesIntoPolygons(fbEdges, pts)
    % 将 freeBoundary(dt) 返回的边集 (Nx2) 组合成一条或多条不连通的边界多边形。
    % 返回一个 cell 数组，每个 cell 是 size(M,2) = M 行 2 列的顶点序列。
    %
    % 输入:
    %   fbEdges:  (Nx2) 的顶点索引，每行定义一条边
    %   pts:      (Px2) 的所有点坐标 (dt.Points)
    %
    % 输出:
    %   polygons: 1 x K 的 cell，每个 cell 是一个多边形顶点坐标(顺序连接)

    % 建立一个邻接表: edgeGraph
    % key: 节点索引 -> value: 与之相连的另一个节点索引
    G = containers.Map('KeyType','uint32','ValueType','any');
    for i = 1:size(fbEdges,1)
        v1 = fbEdges(i,1);
        v2 = fbEdges(i,2);
        if ~isKey(G,v1)
            G(v1) = [];
        end
        if ~isKey(G,v2)
            G(v2) = [];
        end
        G(v1) = [G(v1), v2];
        G(v2) = [G(v2), v1];
    end

    visited = false(size(pts,1),1);
    polygons = {};

    % 遍历所有边界点
    edgePoints = unique(fbEdges(:));
    
    disp("edgePoints is"+edgePoints)

    for ept = edgePoints'
        if visited(ept)
            continue;
        end
        % 从 ept 出发，沿着邻接表一直走，直到回到起始点，形成一个闭合环
        cycle = traceOnePolygon(ept, G, visited);
        visited(cycle) = true;
        % cycle 是顶点索引序列
        polygons{end+1} = pts(cycle, :); %#ok<AGROW> 
    end
end

function cycle = traceOnePolygon(startV, G, visited)
    % 从 startV 出发，跟随邻接表 G 走一圈，得到一个闭合循环(多边形)
    cycle = startV;
    visited(startV) = true;
    currentV = startV;

    while true
        neighbors = G(currentV);
        % 找下一个点：必须是还没用过的，或者能形成闭合环
        nextCandidates = neighbors(~visited(neighbors));
        if isempty(nextCandidates)
            % 没有没访问过的候选，看看是否能回到起点
            % 如果 startV 在 neighbors，就说明闭合；否则可能是破碎线
            if any(neighbors == startV) 
                % 闭合
                return;
            else
                % 没有闭合，可能是无效边界(很少见)
                % 直接跳出
                return;
            end
        else
            % 取第一个未访问的邻居 (对于简单多边形边界通常只有1个)
            nxt = nextCandidates(1);
            cycle = [cycle; nxt]; %#ok<AGROW>
            visited(nxt) = true;
            currentV = nxt;
        end
    end
end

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