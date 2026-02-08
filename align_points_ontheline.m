% === データの読み込み ===
function orderedPoints = align_points_ontheline(data)
X = data(:,1);
Y = data(:,2);
Z = data(:,3);
points = [X, Y, Z];

% === knnsearch による近傍探索 ===
N = size(points, 1);
if N<2
    orderedPoints=points;
else
ordered = zeros(N, 1);
visited = false(N, 1);

% 最初の点を開始点として選ぶ（例: 1番目）
ordered(1) = 1;
visited(1) = true;

for i = 2:N
    current = points(ordered(i-1), :);
    
    % 未訪問点に限定した最近傍探索
    remainingIdx = find(~visited);
    remainingPts = points(remainingIdx, :);
    
    % knnsearchで最も近い点を探す
    [idx, ~] = knnsearch(remainingPts, current, 'K', 1);
    
    % インデックスを元のインデックスに戻す
    nextIdx = remainingIdx(idx);
    ordered(i) = nextIdx;
    visited(nextIdx) = true;
end

% === 並べ替えた点を取得 ===
orderedPoints = points(ordered, :);
end
% === プロット（確認用） ===
% figure;
% plot3(orderedPoints(:,1), orderedPoints(:,2), orderedPoints(:,3), '-o');
% xlabel('X'); ylabel('Y'); zlabel('Z');
% grid on; axis equal;
% title('Sequentially Ordered 3D Points');
end