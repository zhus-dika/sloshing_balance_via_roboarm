% curr_proj = simulinkproject;

% Meshes of the Kinova arm; the model needs them when it opens
addpath(fullfile(fileparts(mfilename('fullpath')),'CAD','Geometry','kinova_meshes'))

% Load parameters
mars_rover_params_all

open_system("rlKinovaBallBalance")
open_system("rlKinovaBallBalance/Kinova Ball Balance")
kinova_params
fluent_params
