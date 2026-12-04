%% Modern Control - Project 1: build all models and run every question
clear; clc; close all;
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'tools'), fullfile(root, 'Q1'), fullfile(root, 'Q2'), ...
        fullfile(root, 'Q3'), fullfile(root, 'Q4'));

diary off;
logFile = fullfile(root, 'results_log.txt');
if exist(logFile, 'file'), delete(logFile); end
diary(logFile);

use_temp_cache;
build_models(true);
q1_main;
q2_main;
q3_main;
q4_main;

diary off;
