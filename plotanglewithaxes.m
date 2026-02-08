%% plot directional vector
figure;
hold on;
grid on;
axis equal;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('3D Vector and Angles with Coordinate Axes');

% 5. 绘制坐标轴
quiver3(0, 0, 0, 1, 0, 0, 'r', 'LineWidth', 1.5, 'MaxHeadSize', 0.5); % X 轴 (红)
quiver3(0, 0, 0, 0, 1, 0, 'g', 'LineWidth', 1.5, 'MaxHeadSize', 0.5); % Y 轴 (绿)
quiver3(0, 0, 0, 0, 0, 1, 'b', 'LineWidth', 1.5, 'MaxHeadSize', 0.5); % Z 轴 (蓝)

% 6. 绘制向量 v
quiver3(0, 0, 0, v(1), v(2), v(3), 'k', 'LineWidth', 2, 'MaxHeadSize', 0.5);

% 7. 显示角度文本
text(v(1)/2, v(2)/2, v(3)/2, sprintf('v = [%g, %g, %g]', v(1), v(2), v(3)), 'FontSize', 12, 'Color', 'k', 'FontWeight', 'bold');
text(1, 0, 0, sprintf('\\theta_X = %.2f°', angles(1)), 'FontSize', 12, 'Color', 'r');
text(0, 1, 0, sprintf('\\theta_Y = %.2f°', angles(2)), 'FontSize', 12, 'Color', 'g');
text(0, 0, 1, sprintf('\\theta_Z = %.2f°', angles(3)), 'FontSize', 12, 'Color', 'b');

% 8. 调整视角
view(45, 30);
hold off;
