clc;
clear;
close all;
%% this is the main file for running the program
tic
%% Set Tool, Work, Machine parameters
Setparameters;
close all;

%% O5001_Initial Positioning
O5001_Initialpositioning;
%% O5002_Plunging
O5002_formatecut;
close all
%% O5003_Generating_Convex
O5003_generatingcutconvex;
%% O5004_Generating_Concave
O5004_generatingcutconcave;
% generating
%% compare
% compare_surf;
toc
%% final result
%% Making GCode  
% MakeCode; 
% addpath("C:\Users\user\Desktop\WANG\Bevel_MATLAB\Bevel_GCode");
MakeCode_TomeSimu;
% addpath("C:\Users\user\Desktop\WANG\Bevel_MATLAB\Bevel_GCode\TOME");
