%% Script to run simulation

% Reset 
clear; close all; clc;

% Add paths
addpath('InEKFergocub')

%% Open Model  
mdl = 'RIEKF_test';
open_system(mdl); % Simulation model

%% Sim Model
sim(mdl);

%% Plot Results
plot_results;

