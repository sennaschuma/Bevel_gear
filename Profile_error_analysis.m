
[Points_Ideal]=PEA_Detect_uncut_point("./mms3_pinion.stl");
x_ideal=Points_Ideal.Location(:,1);
y_ideal=Points_Ideal.Location(:,2);
z_ideal=Points_Ideal.Location(:,3);

function [Points_Ideal]=PEA_Detect_uncut_point(Idealfile)

%% 二つのstlデータを読み込み
Ideal = stlread(Idealfile);
Points_Ideal = Ideal.Points;

%% 座標回転
Points_Ideal=pointCloud(Points_Ideal);
end