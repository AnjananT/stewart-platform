function h = sp_figure(varargin)
%SP_FIGURE  New figure, always light, whatever the desktop theme is.
%
%   h = sp_figure('Position', [100 100 750 450]);
%
% Takes the same arguments as FIGURE. From R2025a MATLAB figures follow the
% desktop theme, so with the IDE in dark mode every print() lands on a black
% background. Report figures should be light, so pin the theme in one place
% instead of in each script.

h = figure(varargin{:});
try
    h.Theme = 'light';        % R2025a and later
catch
    set(h, 'Color', 'w');     % older releases: already light, just make sure
end
set(h, 'InvertHardcopy', 'on');   % print on white, not on the figure colour
end
