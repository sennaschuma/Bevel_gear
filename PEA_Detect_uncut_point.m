function [Points_Ideal, Points_Result]=PEA_Detect_uncut_point(Idealfile,Realfile)
%% シミュレーション上必要なマジックナンバー
angle_rev=6.3; %回転角
Range_X=4; %誤差を見る範囲
Range_Y_max=93.7; 
Range_Y_min=85;
%% 二つのstlデータを読み込み
% Ideal = stlread(Idealfile);
% Points_Ideal = Ideal.Points;
% Result =stlread(Realfile);
% Points_Result = Result.Points;
Ideal = stlread("./mms3_pinion.stl");
Points_Ideal = Ideal.Points;
Result =stlread("./gear_result1.stl");
Points_Result = Result.Points;
%% 座標回転
Points_Ideal=RotateXY(Points_Ideal,angle_rev);
Points_Result=RotateXY(Points_Result,angle_rev);
Points_Ideal=pointCloud(Points_Ideal);
Points_Result=pointCloud(Points_Result);
%% 歯面部分を算出
indices_Ideal=findPointsInROI(Points_Ideal,[-Range_X Range_X Range_Y_min Range_Y_max -100 100]);
indices_Result=findPointsInROI(Points_Result,[-Range_X Range_X Range_Y_min Range_Y_max -100 100]);
Points_Ideal=select(Points_Ideal,indices_Ideal);
Points_Result=select(Points_Result,indices_Result);

function [Points] = RotateXY(Points_origin, angle)
Points_temp=[Points_origin,ones(length(Points_origin(:,1)),1)];
angle_rad=deg2rad(angle);
T=[cos(angle_rad),-sin(angle_rad),0,0;sin(angle_rad),cos(angle_rad),0,0;0,0,1,0;0,0,0,1];
Points=transpose(T*transpose(Points_temp));
Points=Points(:,1:3);
end

end
