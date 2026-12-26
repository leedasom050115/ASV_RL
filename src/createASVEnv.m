clc; clear; close all;

obsInfo = rlNumericSpec([5 1]);
obsInfo.Name = "ASV States";
obsInfo.Description = "x, y, heading, distance, heading error";

actInfo = rlNumericSpec([2 1], ...
    "LowerLimit",[-1; 0], ...
    "UpperLimit",[1; 1]);
actInfo.Name = "rudder and thrust";

env = rlFunctionEnv(obsInfo, actInfo, @asvStepFcn, @asvResetFcn);

disp("ASV Docking RL Environment Created");