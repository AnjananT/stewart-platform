%% Kinematics figure for the report: platform level vs tilted.
% The servo link angles come from the IK (sp_ik). The title shows the tilt
% recovered by forward kinematics (sp_fk), which should match the input.
clear; close all;
p = sp_params();
sp_figure('Position', [100 100 1300 560]);
subplot(1,2,1); sp_plot_pose([0 0], p);
subplot(1,2,2); sp_plot_pose([8 -5], p);
print('-dpng', '-r150', 'kinematics_pose.png');
